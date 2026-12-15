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

"""Relay VR enable requests while the publisher's process lease is valid."""

import signal
import time

from geometry_msgs.msg import Twist
import rclpy
from rclpy.clock import Clock, ClockType
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.signals import SignalHandlerOptions
from std_msgs.msg import Bool, UInt64MultiArray


LEASE_NS = 300_000_000
PERIOD_SEC = 0.05


class PublisherLease:
    """Discard stale requests and require a disabled sample before rearming."""

    def __init__(self):
        self.process = 0
        self.sample = 0
        self.ready = False
        self.enabled = False

    def update(self, data, now):
        if len(data) != 3:
            return
        process, sample, requested = data
        if (not 0 < process <= sample <= now or now - sample >= LEASE_NS
                or requested not in (0, 1) or process < self.process
                or sample <= self.sample):
            return
        self.expire(now)
        if process != self.process:
            self.process, self.ready, self.enabled = process, False, False
        self.sample = sample
        if not requested:
            self.ready = True
        self.enabled = self.ready and bool(requested)

    def expire(self, now):
        if now - self.sample >= LEASE_NS:
            self.enabled = self.ready = False


class VRWatchdog(Node):
    """Keep the stop path alive when a VR publisher exits or hangs."""

    def __init__(self):
        super().__init__('vr_watchdog')
        self.lease = PublisherLease()
        self.last_output = None
        topic = self.declare_parameter('reactivate_topic', '/reactivate').value
        self.reactivate = self.create_publisher(Bool, topic, 10)
        self.base = self.create_publisher(Twist, '/cmd_vel', 10)
        self.status = self.create_publisher(UInt64MultiArray, 'vr/watchdog_status', 1)
        self.request = self.create_subscription(
            UInt64MultiArray, 'vr/publisher_lease', self.on_request, 1
        )
        self.clock = Clock(clock_type=ClockType.STEADY_TIME)
        self.timer = self.create_timer(PERIOD_SEC, self.tick, clock=self.clock)

    def on_request(self, msg):
        self.lease.update(msg.data, time.monotonic_ns())
        self.tick()

    def tick(self):
        now = time.monotonic_ns()
        self.lease.expire(now)
        enabled = self.lease.enabled
        # Repeat false while stopped so a late-joining controller sees the stop.
        if enabled != self.last_output or not enabled:
            self.reactivate.publish(Bool(data=enabled))
        if self.last_output and not enabled:
            self.base.publish(Twist())
            self.get_logger().warning('VR lease disabled; sent reactivate=false.')
        self.last_output = enabled
        self.status.publish(UInt64MultiArray(data=[
            self.lease.process, now, int(self.lease.ready), int(enabled)
        ]))


def main(args=None):
    # Keep the ROS context alive after launch signals its children. With rclpy's
    # default handlers, the context may already be shut down in the finally block.
    rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO)
    stopping = False

    def request_stop(_signal, _frame):
        nonlocal stopping
        stopping = True

    previous = {
        sig: signal.signal(sig, request_stop) for sig in (signal.SIGINT, signal.SIGTERM)
    }
    node = None
    try:
        node = VRWatchdog()
        while not stopping and rclpy.ok():
            rclpy.spin_once(node, timeout_sec=PERIOD_SEC)
    finally:
        try:
            if node is not None and rclpy.ok():
                node.reactivate.publish(Bool(data=False))
                node.base.publish(Twist())
                if not node.reactivate.wait_for_all_acked(Duration(seconds=0.5)):
                    node.get_logger().warning('Shutdown stop acknowledgement timed out.')
        finally:
            if node is not None:
                node.destroy_node()
            rclpy.try_shutdown()
            for sig, handler in previous.items():
                signal.signal(sig, handler)
