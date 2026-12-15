"""Exercise the ROS lease and the gesture state used by all guarded models."""

from types import SimpleNamespace
from unittest.mock import Mock

import numpy as np
import pytest

from robotis_vuer import vr_input_guard
from robotis_vuer.vr_publisher_sg2 import VRTrajectoryPublisher as SG2Publisher
from robotis_vuer.vr_publisher_sh5 import VRTrajectoryPublisher as SH5Publisher
from robotis_vuer.vr_publisher_w2 import W2VRTrajectoryPublisher
from robotis_vuer.vr_watchdog import LEASE_NS, PublisherLease


def test_lease_expires_and_a_restarted_process_must_first_be_disabled():
    lease = PublisherLease()
    start = 10 * LEASE_NS
    lease.update([start, start, 0], start)
    lease.update([start, start + 1, 1], start + 1)
    assert lease.enabled
    lease.expire(start + 1 + LEASE_NS)
    assert not lease.enabled
    new = start + 2 * LEASE_NS
    lease.update([new, new, 1], new)
    assert not lease.enabled
    lease.update([start, start + 1, 1], new + 1)
    assert not lease.enabled
    lease.update([new, new + 2, 0], new + 2)
    assert not lease.enabled
    lease.update([new, new + 3, 1], new + 3)
    assert lease.enabled


def test_lease_holds_disabled_if_enable_arrives_after_timeout():
    lease = PublisherLease()
    start = 10 * LEASE_NS
    lease.update([start, start, 0], start)
    lease.update([start, start + 1, 1], start + 1)
    now = start + 1 + LEASE_NS
    lease.update([start, now, 1], now)
    assert not lease.enabled
    assert not lease.ready


def test_restart_requires_fresh_three_second_gesture(monkeypatch):
    publisher = SH5Publisher
    assert publisher._handle_hand_move is vr_input_guard.VRInputGuard._handle_hand_move
    assert publisher._update_gesture_toggle is vr_input_guard.VRInputGuard._update_gesture_toggle
    state = SimpleNamespace(
        current_session=object(), hand_session=None, last_hand_time=None, last_hand_frame=None,
        vr_input_timeout_sec=.5, feedback_timeout_sec=.25, gesture_hold_duration_sec=3.,
        vr_publishing_enabled=False, gesture_toggle_latched=False,
        left_hand_data=None, right_hand_data=None, get_logger=Mock(), on_valid_hands=Mock(),
    )
    now = SimpleNamespace(value=0.)
    monkeypatch.setattr(vr_input_guard, 'time', SimpleNamespace(monotonic=lambda: now.value))
    for name in (
        '_handle_hand_move', '_valid_start_hands', '_extract_gesture_state', '_stop_for_input_loss',
        'is_vr_publishing_active', '_update_gesture_toggle', '_is_toggle_gesture_active',
        '_cancel_gesture_start', '_input_issue',
    ):
        setattr(state, name, getattr(publisher, name).__get__(state))
    state._set_vr_publishing_enabled = lambda value, **_: setattr(
        state, 'vr_publishing_enabled', value
    )
    requested = []
    state.publisher_lease = SimpleNamespace(
        issue=lambda: None, send=lambda: requested.append(state.vr_publishing_enabled),
    )
    state._publish_zero_cmd_vel = Mock()
    state._cancel_gesture_start()
    joints = np.tile(np.eye(4).flatten(order='F'), (25, 1))
    joints[:, 12] = np.arange(25) * .01
    pose = joints.ravel().tolist()

    def update(frame, combo, valid=True):
        now.value = frame * .125
        state.body_session = state.current_session
        state.last_body_time = state.last_feedback_time = now.value
        state._handle_hand_move(
            {'handFrameId': frame, 'leftValid': valid, 'rightValid': True,
             'left': pose, 'right': pose,
             'leftState': {'pinch': combo, 'squeeze': False},
             'rightState': {'pinch': False, 'squeeze': combo}},
            state.current_session,
        )

    for frame in range(1, 27):
        update(frame, True)
    assert not requested
    update(27, False)
    for frame in range(28, 52):
        update(frame, True)
    assert not requested
    update(52, True)
    assert requested == [True]
    update(53, False)
    for frame in range(54, 79):
        update(frame, True)
    assert requested == [True, False]
    update(79, False)
    for frame in range(80, 105):
        update(frame, True)
    assert requested == [True, False, True]
    update(105, True, valid=False)
    assert requested == [True, False, True, False]
    assert state.left_hand_data is None
    for frame in range(106, 132):
        update(frame, True)
    assert requested == [True, False, True, False]


@pytest.mark.parametrize('model', ['sh5', 'sg2', 'w2', 'hx5'])
def test_launch_starts_watchdog_only_for_guarded_models(model):
    from importlib.util import module_from_spec, spec_from_file_location
    from pathlib import Path

    from launch import LaunchContext
    from launch_ros.actions import Node

    path = Path(__file__).resolve().parents[1] / 'launch' / 'vr.launch.py'
    spec = spec_from_file_location('vr_launch_under_test', path)
    module = module_from_spec(spec)
    spec.loader.exec_module(module)
    context = LaunchContext()
    context.launch_configurations['model'] = model
    launched = [
        action.node_executable
        for action in module.generate_launch_description().entities
        if isinstance(action, Node) and action.condition.evaluate(context)
    ]
    expected = [f'vr_publisher_{model}']
    if model != 'hx5':
        expected.insert(0, 'vr_watchdog')
    assert launched == expected


@pytest.mark.parametrize('publisher', [SH5Publisher, SG2Publisher, W2VRTrajectoryPublisher])
def test_publisher_builds_with_ros_and_startup_is_disabled(monkeypatch, publisher):
    import rclpy

    monkeypatch.setattr(publisher, 'start_vuer_server', lambda self: None)
    rclpy.init()
    node = None
    try:
        node = publisher()
        assert not node.is_vr_publishing_active()
        assert node.publisher_lease.issue()
    finally:
        if node is not None:
            node.destroy_node()
        rclpy.try_shutdown()

def test_sh5_override_uses_watchdog_without_gesture():
    from threading import RLock

    requests = []
    state = SimpleNamespace(
        control_lock=RLock(), _cancel_gesture_start=Mock(), _input_issue=Mock(return_value=None),
        _stop_for_input_loss=Mock(), get_logger=Mock(), enabled=False,
    )

    def set_enabled(value, **_):
        state.enabled = value

    state._set_vr_publishing_enabled = set_enabled
    state.publisher_lease = SimpleNamespace(send=lambda: requests.append(state.enabled))
    SH5Publisher.reactivate_callback(state, SimpleNamespace(data=True))
    assert requests == [True]
    assert state.gesture_toggle_latched
    state._input_issue.return_value = 'watchdog disconnected'
    SH5Publisher.reactivate_callback(state, SimpleNamespace(data=False))
    assert requests == [True, False]
    SH5Publisher.reactivate_callback(state, SimpleNamespace(data=True))
    assert requests == [True, False]
    state._stop_for_input_loss.assert_called_once_with('watchdog disconnected')


@pytest.mark.parametrize('publisher', [SG2Publisher, W2VRTrajectoryPublisher])
def test_controller_buttons_squeeze_and_restart(publisher):
    state = SimpleNamespace(
        arm_requested=False, both_a_buttons_pressed_prev=True, vr_publishing_enabled=True,
        goal_pose_squeeze_threshold=.8, get_logger=Mock(),
        _input_issue=Mock(return_value=None), cmd_vel_pub=Mock(),
    )
    sent = []
    state.publisher_lease = SimpleNamespace(enabled=True, send=lambda: sent.append(state.arm_requested))
    for name in ('_update_arm_buttons', '_both_squeezes_active', '_publish_reactivate',
                 'can_publish_goal_pose', '_stop_for_input_loss'):
        setattr(state, name, getattr(publisher, name).__get__(state))

    def buttons(a=False, b=False, right_squeeze=1.):
        state.left_controller_state = state.right_controller_state = {
            'aButton': a, 'bButton': b,
        }
        state.left_squeeze_value, state.right_squeeze_value = 1., right_squeeze
        state._update_arm_buttons()

    buttons(a=True)
    assert sent == []
    buttons()
    buttons(a=True)
    assert sent == [True]
    assert state.can_publish_goal_pose()
    buttons(a=True, right_squeeze=0.)
    assert sent == [True, False]
    buttons(a=True)
    assert sent == [True, False]
    buttons()
    buttons(a=True)
    buttons(b=True)
    assert sent == [True, False, True, False]
    buttons(a=True)
    state._stop_for_input_loss('controller stream interrupted')
    assert not state.can_publish_goal_pose()
    buttons(a=True)
    assert sent == [True, False, True, False, True, False]
