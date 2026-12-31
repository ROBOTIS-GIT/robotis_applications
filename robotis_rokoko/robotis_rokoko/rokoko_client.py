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

"""Read Rokoko Smartgloves and the Coil Pro from the Rokoko device SDK (RGMP over TCP)."""

import json
import re
import socket
import struct
import threading
import time

import numpy as np
from scipy.spatial.transform import Rotation

SIDES = ('left', 'right')
MAX_AGE = 0.3  # s
FORMAT = {'FLOAT': 'f', 'UINT32': 'I', 'INT32': 'i', 'DOUBLE': 'd', 'UINT64': 'Q'}
PREFIX = struct.Struct('<II')  # message kind and payload size
HEADER = struct.Struct('<IIQ')  # device, group and timestamp in microseconds
POSE = struct.Struct('<7f')  # position (xyz) and quaternion (xyzw)
NED_TO_ZUP = Rotation.from_quat([1, 0, 0, 0])
OPENXR_TO_ZUP = Rotation.from_euler('x', 90, degrees=True)


def valid_pose(values):
    """Reject non-finite data and zero quaternions before constructing a Rotation."""
    return np.isfinite(values).all() and np.any(values[-4:])


class RgmpClient(threading.Thread):
    """Keep the latest sample of each hand."""

    def __init__(self, host, port):
        super().__init__(daemon=True)
        self.address = host, port
        self.latest = {}
        self.start()

    def run(self):
        while True:
            try:
                self.devices = {}
                with socket.create_connection(self.address, timeout=3.0) as sock, \
                        sock.makefile('rb') as stream:
                    while True:
                        kind, size = PREFIX.unpack(stream.read(PREFIX.size))
                        payload = stream.read(size)
                        if len(payload) != size:
                            raise OSError('Incomplete RGMP payload')
                        if kind == 1:
                            self.define(json.loads(payload))
                        elif kind == 2:
                            device, group, stamp = HEADER.unpack_from(payload)
                            if device in self.devices:
                                self.decode(self.devices[device], group, stamp, payload)
            except (OSError, ValueError, KeyError, struct.error):
                self.latest.clear()
                time.sleep(1.0)

    def keep(self, side, stamp, sample):
        previous = self.latest.get(side)
        if previous is None or stamp > previous['stamp']:
            self.latest[side] = {**sample, 'stamp': stamp, 'time': time.monotonic()}

    def read(self):
        """Return the samples of the left and right hand, None for a lost one."""
        now = time.monotonic()
        samples = [self.latest.get(side) for side in SIDES]
        return [s if s and now - s['time'] < MAX_AGE else None for s in samples]


class SolvedHands(RgmpClient):
    """Forearm and hand rotations (xyzw, Z up) of each glove from the hand solver."""

    def define(self, definition):
        groups = {
            g['name']: (g.get('group_id', g.get('id', i)),
                        [s['target_frame'] for s in g['streams']])
            for i, g in enumerate(definition.get('groups') or [])}
        forearm = next((groups[n][0] for n in ('joints_world', 'joints_local')
                        if n in groups and groups[n][1]
                        and groups[n][1][0].endswith('_fore_arm')), None)
        if (definition.get('device_type') == 'solved_hand' and forearm is not None
                and 'joints_openxr' in groups):
            group, frames = groups['joints_openxr']
            self.devices[definition['device_id']] = {
                'side': definition['device_info']['hand'], 'forearm_group': forearm,
                'hand_group': group, 'wrist': HEADER.size + POSE.size * frames.index('xr_wrist')}

    def decode(self, device, group, stamp, payload):
        if group == device['forearm_group']:
            device['arm_sample'] = stamp, POSE.unpack_from(payload, HEADER.size)
        elif group == device['hand_group']:
            device['hand_sample'] = stamp, POSE.unpack_from(payload, device['wrist'])
        else:
            return
        if 'arm_sample' not in device or 'hand_sample' not in device:
            return
        arm_stamp, forearm = device['arm_sample']
        hand_stamp, wrist = device['hand_sample']
        if arm_stamp != hand_stamp:
            return
        if not valid_pose(wrist) or not valid_pose(forearm):
            self.latest.pop(device['side'], None)
            return
        self.keep(device['side'], stamp, {
            'forearm': (NED_TO_ZUP * Rotation.from_quat(forearm[3:])).as_quat(),
            'hand': (OPENXR_TO_ZUP * Rotation.from_quat(wrist[3:])).as_quat(),
            # Without a Coil Pro the solver places the wrist at the origin.
            'in_coil_frame': not np.allclose(wrist[:3], 0.0)})


class CoilPro(RgmpClient):
    """Position of each forearm sensor in the Coil Pro frame, and gravity as it feels it."""

    STREAMS = {
        ('arm_sensor', 'TRANSFORM', 'coil_pro'): 'coil',
        ('arm_sensor', 'TRANSFORM', 'hub'): 'arm',
        ('hub', 'ORIENTATION', 'LTP_NED'): 'hub',
        ('arm_sensor', 'CUSTOM', 'coil_pro'): 'residual',
        ('arm_sensor', 'STATUS_FLAGS', 'coil_pro'): 'flags'}
    MAX_RESIDUAL = 50.0  # %
    MAX_DISTANCE = 2.0  # m

    def define(self, definition):
        if not definition.get('groups'):
            return
        offset, streams, bits = HEADER.size, {}, {}
        group = definition['groups'][0]
        for s in group['streams']:
            match = re.fullmatch(r'(\w+?)(?:\[(\d+)\])?', s['data_type'])
            if not match or match[1] not in FORMAT:
                return
            kind, count = match.groups()
            layout = '<' + FORMAT[kind] * int(count or 1)
            name = self.STREAMS.get(
                (s['target_frame'], s['measure_type'], s.get('reference_frame')))
            if name:
                streams[name] = offset, layout
            if name == 'flags':
                bits = {flag: int(bit) for bit, flag in s['bit_mapping'].items()}
            offset += struct.calcsize(layout)
        if len(streams) == len(self.STREAMS):
            self.devices[definition['device_id']] = (
                definition['device_info'].get('hand'), group.get('group_id', group.get('id', 0)),
                streams, bits)

    def decode(self, device, group, stamp, payload):
        side, group_id, streams, bits = device
        if group != group_id:
            return
        value = {name: np.array(struct.unpack_from(layout, payload, offset))
                 for name, (offset, layout) in streams.items()}
        if (not all(valid_pose(value[key]) for key in ('coil', 'arm', 'hub'))
                or not 1e-6 <= np.linalg.norm(value['coil'][:3]) <= self.MAX_DISTANCE):
            self.latest.pop(side, None)
            return
        flags = {name: int(value['flags'][0]) >> bit & 1 for name, bit in bits.items()}
        forearm = (NED_TO_ZUP * Rotation.from_quat(value['hub'])
                   * Rotation.from_quat(value['arm'][3:]))
        self.keep(side, stamp, {
            'position': value['coil'][:3],
            'up': (Rotation.from_quat(value['coil'][3:]) * forearm.inv()).apply([0, 0, 1]),
            'forearm': forearm.as_quat(),
            'tracked': bool(flags.get('is_coil_pro_present', 1)
                            and flags.get('emf_flip_decided', 1)
                            and not flags.get('is_emf_saturated', 0)
                            and 0 <= value['residual'][0] < self.MAX_RESIDUAL)})


class RokokoGloves:
    """Join the solved hands and the Coil Pro."""

    def __init__(self, host):
        self.hands, self.coil = SolvedHands(host, 12277), CoilPro(host, 12276)
        self.reset()

    def reset(self):
        self.last_points = None
        self.input_time = self.coil_time = None

    def read(self):
        """Return forearms, hands, Coil Pro positions and up (None if not tracked), or None."""
        solved, coil = self.hands.read(), self.coil.read()
        if None in solved:
            return None
        oldest = min(hand['time'] for hand in solved)
        forearms, hands = (np.array([s[k] for s in solved]) for k in ('forearm', 'hand'))
        for i, (hand, sensor) in enumerate(zip(solved, coil)):
            if hand['in_coil_frame']:
                if sensor is None:
                    return None
                oldest = min(oldest, sensor['time'])
                upright = Rotation.from_quat(sensor['forearm'])
                hands[i] = (upright * Rotation.from_quat(forearms[i]).inv()
                            * Rotation.from_quat(hands[i])).as_quat()
                forearms[i] = sensor['forearm']
        self.input_time = oldest
        if not all(sensor and sensor['tracked'] for sensor in coil):
            return forearms, hands, None, None
        self.coil_time = min(oldest, *(sensor['time'] for sensor in coil))
        points, ups = (np.array([sensor[k] for sensor in coil]) for k in ('position', 'up'))
        if self.last_points is not None:
            points[(points * self.last_points).sum(1) < 0] *= -1
        self.last_points = points
        return forearms, hands, points, ups
