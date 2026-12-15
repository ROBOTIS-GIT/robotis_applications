#
# Copyright 2026 ROBOTIS CO., LTD.
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.
#

"""Shared hand-gesture and input guard for VR publishers."""

import math
import time

import numpy as np


class VRInputGuard:

    def joint_feedback_callback(self, msg):
        with self.control_lock:
            now = time.monotonic()
            previous = self.last_feedback_time
            if (previous is not None and now - previous >= self.feedback_timeout_sec):
                self._stop_for_input_loss('joint feedback interrupted')
            if (not msg.name or len(msg.name) != len(msg.position)
                    or not all(math.isfinite(value) for value in msg.position)):
                self.last_feedback_time = None
                self._stop_for_input_loss('invalid joint feedback')
                return
            self.last_feedback_time = now

    def _input_issue(self, now):
        if (self.last_feedback_time is None
                or now - self.last_feedback_time >= self.feedback_timeout_sec):
            return 'joint feedback expired'
        if (self.hand_session is not self.current_session or self.last_hand_time is None
                or now - self.last_hand_time >= self.vr_input_timeout_sec
                or self.left_hand_data is None or self.right_hand_data is None):
            return 'hand tracking expired'
        if (self.body_session is not self.current_session or self.last_body_time is None
                or now - self.last_body_time >= self.vr_input_timeout_sec):
            return 'body tracking or VR connection expired'
        return self.publisher_lease.issue()

    def check_input_watchdog(self):
        with self.control_lock:
            issue = self._input_issue(time.monotonic())
            if issue and (self.is_vr_publishing_active() or self.gesture_start_armed):
                self._stop_for_input_loss(issue)

    def _stop_for_input_loss(self, issue):
        self._cancel_gesture_start()
        self.gesture_toggle_latched = False
        self.left_hand_data = self.right_hand_data = None
        if self.is_vr_publishing_active():
            self.vr_publishing_enabled = False
            self.publisher_lease.send()
            self._publish_zero_cmd_vel()
            self.get_logger().warning(f'[WATCHDOG] VR teleop disabled: {issue}.')

    def is_vr_publishing_active(self):
        """Return current VR publishing state."""
        return bool(self.vr_publishing_enabled)

    def _is_toggle_gesture_active(self, left_state, right_state):
        """Return True when one hand pinches and the other hand squeezes."""
        if left_state is None or right_state is None:
            return False
        return (
            (left_state['pinch'] and right_state['squeeze'])
            or (right_state['pinch'] and left_state['squeeze'])
        )

    def _cancel_gesture_start(self):
        """Require a tracked release before another start attempt."""
        self.gesture_start_armed = False
        self.gesture_combo_hold_start_time = None
        self.gesture_countdown_last_logged_sec = None
        self.gesture_combo_active_prev = False

    def _valid_start_hands(self, hand_event, left_state, right_state):
        for side, state in (('left', left_state), ('right', right_state)):
            if hand_event.get(side + 'Valid') is not True or state is None:
                return False
            raw_state = hand_event.get(side + 'State')
            if not isinstance(raw_state, dict) or any(
                type(raw_state.get(key)) is not bool for key in ('pinch', 'squeeze')
            ):
                return False
            if not all(math.isfinite(state[key]) for key in ('pinchValue', 'squeezeValue')):
                return False
            try:
                pose = np.asarray(hand_event.get(side), dtype=np.float64)
            except (ValueError, TypeError, OverflowError):
                return False
            if pose.shape != (400,) or not np.isfinite(pose).all():
                return False
            positions = pose.reshape(25, 16)[:, 12:15]
            if np.all(positions[[4, 9, 14]] == positions[11]):
                return False
        return True

    def _update_gesture_toggle(self, left_state, right_state):
        """Toggle VR publishing after holding the gesture combo for 3 seconds."""
        combo_active = self._is_toggle_gesture_active(left_state, right_state)
        now_sec = time.monotonic()
        if not self.is_vr_publishing_active():
            if not combo_active:
                self.gesture_start_armed = True
            elif not self.gesture_start_armed:
                return

        if not combo_active:
            if self.gesture_combo_active_prev and not self.gesture_toggle_latched:
                self.get_logger().info(
                    '[GESTURE] Toggle gesture interrupted.'
                )
            self.gesture_combo_hold_start_time = None
            self.gesture_toggle_latched = False
            self.gesture_countdown_last_logged_sec = None
            self.gesture_combo_active_prev = False
            return

        if self.gesture_combo_hold_start_time is None:
            self.gesture_combo_hold_start_time = now_sec
            self.gesture_countdown_last_logged_sec = None
            target_state = 'ENABLE' if not self.is_vr_publishing_active() else 'PAUSE'
            self.get_logger().info(
                f'[GESTURE] Toggle detected. Hold for 3.0s to {target_state} VR teleop.'
            )
            self.gesture_combo_active_prev = True
            return

        held_sec = now_sec - self.gesture_combo_hold_start_time
        remaining_sec = max(0.0, self.gesture_hold_duration_sec - held_sec)
        countdown_sec = int(math.ceil(remaining_sec))
        if (
            not self.gesture_toggle_latched
            and held_sec < self.gesture_hold_duration_sec
            and countdown_sec != self.gesture_countdown_last_logged_sec
        ):
            self.get_logger().info(
                f'[GESTURE] Hold countdown: {countdown_sec}s'
            )
            self.gesture_countdown_last_logged_sec = countdown_sec

        if held_sec < self.gesture_hold_duration_sec or self.gesture_toggle_latched:
            return

        new_state = not self.is_vr_publishing_active()
        if new_state:
            issue = self._input_issue(now_sec)
            if issue:
                self._stop_for_input_loss(issue)
                return
        # A later activation always requires a fresh, tracked release.
        self.gesture_start_armed = False
        self._set_vr_publishing_enabled(new_state, reset_references=new_state)
        self.publisher_lease.send()
        status_text = 'activated' if new_state else 'disabled'
        self.get_logger().info(f'[GESTURE] VR teleop {status_text}.')
        self.gesture_toggle_latched = True
        self.gesture_countdown_last_logged_sec = None
        self.gesture_combo_active_prev = True

    async def on_hand_move(self, event, session):
        with self.control_lock:
            if session is not self.current_session:
                return
            self._handle_hand_move(event.value, session)

    def _handle_hand_move(self, hand_event, session):
        now = time.monotonic()
        if (self.last_hand_time is not None
                and now - self.last_hand_time >= self.vr_input_timeout_sec):
            self._stop_for_input_loss('hand frames interrupted')
        try:
            frame_id = hand_event.get('handFrameId')
            if self.hand_session is not session:
                self.hand_session = session
                self.last_hand_frame = None
            if type(frame_id) is not int or frame_id < 1:
                self._stop_for_input_loss('missing hand frame number')
                return
            if self.last_hand_frame is not None and frame_id <= self.last_hand_frame:
                if frame_id < self.last_hand_frame:
                    self._stop_for_input_loss('out-of-order hand frame')
                return
            self.last_hand_frame = frame_id

            left_state = self._extract_gesture_state(hand_event.get('leftState'))
            right_state = self._extract_gesture_state(hand_event.get('rightState'))
            if not self._valid_start_hands(hand_event, left_state, right_state):
                self._stop_for_input_loss('invalid hand tracking')
                return
            self.left_hand_data = np.asarray(hand_event['left'], dtype=np.float64)
            self.right_hand_data = np.asarray(hand_event['right'], dtype=np.float64)
            self.last_hand_time = now
            if not self.is_vr_publishing_active() and self._input_issue(now):
                self._cancel_gesture_start()
                return
            self._update_gesture_toggle(left_state, right_state)
            self.on_valid_hands()
        except (AttributeError, TypeError, ValueError, OverflowError) as exc:
            self._stop_for_input_loss('malformed hand tracking')
            self.get_logger().error(f'Error in hand move event: {exc}')

    def _extract_gesture_state(self, hand_state):
        """Extract hand gesture booleans/values from dict-like/object payload."""
        if hand_state is None:
            return None
        if isinstance(hand_state, dict):
            return {
                'pinch': bool(hand_state.get('pinch', False)),
                'squeeze': bool(hand_state.get('squeeze', False)),
                'tap': bool(hand_state.get('tap', False)),
                'pinchValue': float(hand_state.get('pinchValue', 0.0)),
                'squeezeValue': float(hand_state.get('squeezeValue', 0.0)),
                'tapValue': float(hand_state.get('tapValue', 0.0)),
            }

        return {
            'pinch': bool(getattr(hand_state, 'pinch', False)),
            'squeeze': bool(getattr(hand_state, 'squeeze', False)),
            'tap': bool(getattr(hand_state, 'tap', False)),
            'pinchValue': float(getattr(hand_state, 'pinchValue', 0.0)),
            'squeezeValue': float(getattr(hand_state, 'squeezeValue', 0.0)),
            'tapValue': float(getattr(hand_state, 'tapValue', 0.0)),
        }

    def on_valid_hands(self):
        """SH5 consumes cached hands when a body frame arrives."""
