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
# Author: Dayeon Woo

"""Teleoperate the arms of the AI Worker with Rokoko gloves and a Coil Pro."""

from pathlib import Path
import threading
import time

from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import PoseStamped, Twist
import numpy as np
import rclpy
from rclpy.clock import Clock, ClockType
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from robotis_rokoko.arm_estimator import (
    ArmEstimator, BODY_TO_BASE, elevation, FOREARM, forearm_direction, FPS, OUT, POSES,
    SHOULDER_WIDTH, SHOULDERS, unit, UPPER_ARM, wrap, wrist_from_shoulder)
from robotis_rokoko.rokoko_client import MAX_AGE, RokokoGloves, SIDES
from robotis_vuer.vr_publisher_lease import VRPublisherLease
from scipy.spatial.transform import Rotation
from std_msgs.msg import Bool
from tf2_ros import Buffer, TransformException, TransformListener

HOLD = 3 * FPS
GLOVE_TIMEOUT = 1.0  # s
POSE_LIMIT = 30  # deg
MIN_FINGER_ELEVATION = 20  # deg
MAX_PALM_TILT = 45  # deg
MAX_WRIST_SPEED = 0.7  # m/s
MAX_WRIST_TURN = np.radians(270)  # rad/s
WRIST_FRAMES = Rotation.from_rotvec([[0, 0, 0], [0, 0, np.pi]])
BASE_ANGULAR_KP = 2.0
BASE_MAX_ANGULAR_VELOCITY = 0.5  # rad/s
BASE_DEADZONE = np.radians(10)
STEPS = [text for text, _, _ in POSES] + [
    'Press your palms together in front of your chest, fingertips up']


def limit_step(old, new, speed):
    """Limit the wrists so that the controller does not stop for a jump of the goal."""
    reach = sum(length * np.linalg.norm(b - a, axis=1)
                for length, a, b in zip((UPPER_ARM, FOREARM), old, new)).max()
    part = min(1.0, speed * MAX_WRIST_SPEED / FPS / (reach + 1e-9))
    turn = (new[2] * old[2].inv()).as_rotvec()
    turn *= np.minimum(
        1, speed * MAX_WRIST_TURN / FPS / (np.linalg.norm(turn, axis=1, keepdims=True) + 1e-9))
    upper, fore = (unit(a + part * (b - a)) for a, b in zip(old[:2], new))
    return upper, fore, Rotation.from_rotvec(turn) * old[2]


def forearms_moved(a, b):
    change = Rotation.from_quat(a) * Rotation.from_quat(b).inv()
    return change.magnitude().max() > np.radians(5)


def wrists_moved(a, b):
    return np.linalg.norm(a[0] - b[0], axis=1).max() > 0.05


class RokokoTeleop(Node):
    """Publish shoulder, elbow and wrist poses for arm_retargeting."""

    def __init__(self):
        super().__init__('rokoko_teleop')
        host = self.declare_parameter('host', '127.0.0.1').value
        self.speed = self.declare_parameter('speed', 1.0).value
        if not 0.0 < self.speed <= 1.0:
            raise ValueError('speed must be in the range (0, 1]')
        turn_base = self.declare_parameter('turn_base', False).value
        self.control_lock = threading.RLock()
        self.lease = VRPublisherLease(self, Clock(clock_type=ClockType.STEADY_TIME))
        self.pose_publishers = {
            (side, joint): self.create_publisher(
                PoseStamped, f'/{side[0]}_{joint}_pose', qos_profile_sensor_data)
            for side in SIDES for joint in ('shoulder', 'elbow', 'wrist')}
        self.create_subscription(Bool, '/reference_diverged', self.on_diverged, 10)
        self.create_subscription(Bool, '/vr/reactivate', self.on_reactivate, 10)
        self.estimator = ArmEstimator(
            Path(get_package_share_directory('robotis_rokoko')) / 'models')
        self.gloves = RokokoGloves(host)
        self.base_publisher = None
        if turn_base:
            self.base_publisher = self.create_publisher(Twist, '/cmd_vel', 10)
            self.tf_buffer = Buffer()
            self.tf_listener = TransformListener(self.tf_buffer, self)
            self.create_timer(1 / FPS, self.turn_base)
        self.reset()
        self.create_timer(1 / FPS, self.tick)
        self.get_logger().info(
            'Ready, start with: '
            'ros2 topic pub --once /vr/reactivate std_msgs/msg/Bool "{data: true}"')

    def reset(self):
        self.stage, self.still, self.poses = None, [], []
        self.gloves.reset()
        self.goal, self.started, self.diverged = None, None, False
        self.coil_tracking = None
        self.base_start = None

    def hint(self, text):
        self.get_logger().info(text, throttle_duration_sec=1.0)

    def wait(self, text):
        self.still = []
        self.hint(text)

    def held(self, sample, moved):
        """Return whether the operator stood still for HOLD samples."""
        if self.still and moved(sample, self.still[0]):
            self.still = []
        self.still.append(sample)
        left = max(1, int(np.ceil((HOLD - len(self.still)) / FPS)))
        self.hint(f'Good, hold still  {left} s')
        return len(self.still) >= HOLD

    def ask(self, stage, number, count=len(STEPS)):
        self.stage, self.still = stage, []
        self.get_logger().info(
            f'[{number}/{count}] {STEPS[number - 1 if number < count else -1]}')

    def on_reactivate(self, msg):
        if msg.data == (self.stage is not None):
            return
        self.reset()
        if msg.data:
            sample = self.gloves.read()
            self.ask(self.hold_start_pose, 1,
                     len(STEPS) if sample and sample[2] is not None else 2)
        else:
            self.get_logger().info('Stopped')
            self.halt()

    def on_diverged(self, msg):
        # the controller takes 3 s to start
        if msg.data and self.started is not None and time.monotonic() - self.started > 3:
            self.diverged = True
            self.get_logger().error(
                'The controller does not follow: match the pose of the robot or start again',
                throttle_duration_sec=5.0)

    def is_vr_publishing_active(self):
        return self.started is not None

    def _stop_for_input_loss(self, issue):
        """Stop the robot until the next start, also called by the lease."""
        self.reset()
        self.get_logger().error(f'Robot stopped: {issue}')
        self.halt()

    def halt(self):
        self.lease.send()
        self.publish_base(0.0)

    def tick(self):
        if not self.stage:
            return
        last_input = self.gloves.input_time
        if (self.started is not None and last_input is not None
                and time.monotonic() - last_input >= GLOVE_TIMEOUT):
            self._stop_for_input_loss(f'no glove signal for {GLOVE_TIMEOUT:g} s')
            return
        sample = self.gloves.read()
        if sample is None:
            if self.started is None:
                self.wait('No glove signal, waiting')
        elif self.gloves.input_time != last_input:
            # Do not advance calibration or the GRU twice on a cached frame.
            self.stage(*sample)

    def hold_start_pose(self, forearms, hands, points, ups):
        """Calibrate the gloves once both forearms are level with the thumbs up."""
        off = 90 - elevation(Rotation.from_quat(forearms).as_matrix()[:, :, 0] * OUT)
        if off.max() > POSE_LIMIT:
            self.wait('Forearms level, thumbs up (left {:.0f}, right {:.0f} deg off, '
                      'needs at most {})'.format(*off, POSE_LIMIT))
        elif self.held(forearms, forearms_moved):
            self.estimator.calibrate(forearms, hands)
            if points is None:
                self.ask(self.hold_palms, 2, 2)
            else:
                rot = self.estimator.rotations(forearms, hands)
                self.poses = [(points, rot[:, 0], ups)]
                self.ask(self.hold_poses, 2)

    def hold_poses(self, forearms, hands, points, ups):
        """Collect the rest of POSES to find the Coil Pro."""
        if points is None:
            self.wait('No Coil Pro signal, waiting')
            return
        done = len(self.poses)
        rot = self.estimator.rotations(forearms, hands)
        off = elevation(forearm_direction(rot)) - elevation(POSES[done][2])
        if np.abs(off).max() > POSE_LIMIT:
            self.wait(', '.join(f'{side.capitalize()} arm {"lower" if o > 0 else "higher"}'
                                for side, o in zip(SIDES, off) if abs(o) > POSE_LIMIT))
            return
        if np.linalg.norm(points - self.poses[-1][0], axis=1).min() < 0.15:
            self.wait('Stretch your arms further')
            return
        if not self.held((points, rot[:, 0], ups), wrists_moved):
            return
        self.poses.append(tuple(np.mean(v, 0) for v in zip(*self.still[-HOLD // 2:])))
        if done + 1 < len(POSES):
            self.ask(self.hold_poses, done + 2)
            return
        error = self.estimator.find_coil(*(np.array(v) for v in zip(*self.poses)))
        if not (error <= 0.5 and self.estimator.max_pose_error < UPPER_ARM + FOREARM):
            self.reset()
            self.get_logger().error('The hand positions do not fit together. Starting over')
            self.ask(self.hold_start_pose, 1)
        else:
            self.get_logger().info(f'Found the Coil Pro, hand distance error {100 * error:.0f} cm')
            self.ask(self.hold_palms, len(STEPS))

    def hold_palms(self, forearms, hands, points, ups):
        """Wait for pressed palms, which tell how far the gloves and the Coil Pro disagree."""
        fingers, palm, _ = self.estimator.palms(forearms, hands)
        if fingers.min() < MIN_FINGER_ELEVATION:
            self.wait('Point your fingertips up (left {:.0f}, right {:.0f} deg, '
                      'needs at least {})'.format(*fingers, MIN_FINGER_ELEVATION))
        elif np.abs(palm).max() > MAX_PALM_TILT:
            self.wait('Press your palms together (tilted left {:.0f}, right {:.0f} deg, '
                      'needs at most {})'.format(*np.abs(palm), MAX_PALM_TILT))
        elif self.estimator.coil_maps and points is None:
            self.wait('No Coil Pro signal, waiting')
        elif (self.estimator.coil_maps
              and np.linalg.norm(np.subtract(*self.estimator.wrists(points))) >= SHOULDER_WIDTH):
            self.wait('Bring your wrists closer and press your palms together')
        elif self.held(forearms, forearms_moved):
            self.estimator.press_palms(forearms, hands, points)
            self.stage = self.drive
            self.get_logger().info(
                'Ready! Go back to the start pose, the robot follows in about 3 s')

    def drive(self, forearms, hands, points, ups):
        """Send the arms, and enable the robot once the controller has a goal."""
        if self.goal and self.started is None:
            issue = self.lease.issue()
            if issue:
                self.get_logger().warning(
                    f'Cannot start the robot: {issue}', throttle_duration_sec=2.0)
            else:
                self.started = time.monotonic()
                self.lease.send()
                if self.started is None:  # the lease was revoked during send()
                    return
        tracking = self.estimator.coil_maps is not None and points is not None
        if tracking != self.coil_tracking:
            self.coil_tracking = tracking
            if tracking:
                self.get_logger().info('Coil Pro tracking enabled')
            else:
                self.get_logger().warning('No Coil Pro tracking, using glove-only estimation')
        self.publish_arms(*self.estimator.step(forearms, hands, points))

    def publish_arms(self, upper, fore, hands):
        wrists = Rotation.from_matrix(hands) * WRIST_FRAMES
        if self.goal:
            upper, fore, wrists = limit_step(self.goal, (upper, fore, wrists), self.speed)
        self.goal = upper, fore, wrists
        stamp = self.get_clock().now().to_msg()
        level = 0.0, 0.0, 0.0, 1.0
        shoulders = SHOULDERS @ BODY_TO_BASE.T
        elbows = shoulders + UPPER_ARM * upper
        wrist_points = shoulders + wrist_from_shoulder(upper, fore)
        for side, shoulder, elbow, wrist, turn in zip(
                SIDES, shoulders, elbows, wrist_points, wrists.as_quat()):
            for joint, position, quat in (('shoulder', shoulder, level), ('elbow', elbow, level),
                                          ('wrist', wrist, turn)):
                m = PoseStamped()
                m.header.stamp, m.header.frame_id = stamp, 'base_link'
                p, q = m.pose.position, m.pose.orientation
                p.x, p.y, p.z = map(float, position)
                q.x, q.y, q.z, q.w = map(float, quat)
                self.pose_publishers[side, joint].publish(m)

    def turn_base(self):
        """Turn the base as far as the chest turned since the start."""
        speed = 0.0
        if (self.started is not None and not self.diverged and self.coil_tracking
                and time.monotonic() - self.gloves.coil_time < MAX_AGE):
            try:
                q = self.tf_buffer.lookup_transform(
                    'odom', 'base_link', rclpy.time.Time()).transform.rotation
                heading = 2 * np.arctan2(q.z, q.w)
                if self.base_start is None:
                    self.base_start = heading
                off = wrap(self.estimator.heading - heading + self.base_start)
                if abs(off) > BASE_DEADZONE:
                    speed = np.clip(BASE_ANGULAR_KP * off, -BASE_MAX_ANGULAR_VELOCITY,
                                    BASE_MAX_ANGULAR_VELOCITY)
            except TransformException:
                pass
        self.publish_base(speed)

    def publish_base(self, speed):
        if self.base_publisher:
            m = Twist()
            m.angular.z = float(speed)
            self.base_publisher.publish(m)


def main(args=None):
    rclpy.init(args=args)
    try:
        rclpy.spin(RokokoTeleop())
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
