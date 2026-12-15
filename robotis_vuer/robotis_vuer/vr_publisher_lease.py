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

"""Publisher side of the lease shared by the hand-gesture VR launch modes."""

import time

from robotis_vuer.vr_watchdog import LEASE_NS, PERIOD_SEC
from std_msgs.msg import UInt64MultiArray


class VRPublisherLease:

    def __init__(self, node, clock):
        self.node = node
        self.process = time.monotonic_ns()
        self.status_time = 0
        self.ready = self.enabled = False
        self.pub = node.create_publisher(UInt64MultiArray, 'vr/publisher_lease', 1)
        self.sub = node.create_subscription(
            UInt64MultiArray, 'vr/watchdog_status', self.on_status, 1
        )
        self.timer = node.create_timer(PERIOD_SEC, self.send, clock=clock)

    def on_status(self, msg):
        if len(msg.data) != 4:
            return
        process, sample, ready, enabled = msg.data
        now = time.monotonic_ns()
        if (process != self.process or not self.status_time < sample <= now
                or now - sample >= LEASE_NS):
            return
        with self.node.control_lock:
            if self.node.is_vr_publishing_active() and (
                not ready or (self.enabled and not enabled)
            ):
                self.node._stop_for_input_loss('publisher lease revoked')
            self.status_time, self.ready, self.enabled = sample, bool(ready), bool(enabled)

    def issue(self):
        if not self.ready or time.monotonic_ns() - self.status_time >= LEASE_NS:
            return 'publisher watchdog unavailable'
        return None

    def send(self):
        with self.node.control_lock:
            enabled = self.node.is_vr_publishing_active()
            if enabled and self.issue():
                self.node._stop_for_input_loss('publisher watchdog unavailable')
                return
            self.pub.publish(UInt64MultiArray(data=[
                self.process, time.monotonic_ns(), int(enabled)
            ]))
