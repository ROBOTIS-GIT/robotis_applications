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

"""Estimate the arms of the operator from Rokoko gloves and a Coil Pro."""

import numpy as np
from scipy.optimize import least_squares
from scipy.spatial.transform import Rotation

# Fixed by the training: sample rate, reference skeleton (m) and input scales
FPS = 30
SHOULDER_WIDTH = 0.302
UPPER_ARM = 0.267
FOREARM = 0.222
RATE_SCALE = 5  # rad/s
POSITION_SCALE = 0.5  # m

PALMS_WRIST_GAP = 0.07  # m
PALMS_REACH = 0.15  # m, the palms correction fades out over this distance

# Body frame of the networks: Z up, the operator faces -Y, x is the left. A T pose is the identity.
BODY_TO_BASE = np.array([[0.0, -1, 0], [1, 0, 0], [0, 0, 1]])
MIRROR = np.diag([-1.0, 1, 1])
AS_LEFT = np.stack([np.ones(3), MIRROR.diagonal()])
OUT = AS_LEFT[:, :1]  # forearm x points to the hand on the left, to the elbow on the right
SHOULDERS = OUT * [SHOULDER_WIDTH / 2, 0, 0]

DOWN, AHEAD, OUTWARD = np.array([[0.0, 0, -1], [0, -1, 0], [1, 0, 0]])
STRAIGHT_AHEAD = ('Both arms straight ahead', AHEAD, AHEAD)
POSES = (
    ('Upper arms at your sides, elbows 90 deg, forearms ahead, thumbs up', DOWN, AHEAD),
    ('Both arms straight down', DOWN, DOWN),
    STRAIGHT_AHEAD,
    ('Both arms straight out to the sides', OUTWARD, OUTWARD))


def unit(v):
    return v / np.linalg.norm(v, axis=-1, keepdims=True)


def rot_z(angle):
    return Rotation.from_rotvec(np.multiply.outer(angle, [0, 0, 1])).as_matrix()


def wrap(angle):
    return (angle + np.pi) % (2 * np.pi) - np.pi


def both(left):
    """Stack a rotation of the left arm and its mirror image for the right one."""
    return np.stack([left, MIRROR @ left @ MIRROR])


OPENXR_HAND = both(np.array([[0.0, 0, -1], [-1, 0, 0], [0, 1, 0]]))
START = both(np.array([[0.0, 0, 1], [-1, 0, 0], [0, -1, 0]]))


def elevation(v):
    """Return the degrees above the horizon."""
    return np.degrees(np.arcsin(np.clip(v[..., 2], -1, 1)))


def matrices(forearms, hands):
    """Return side x (forearm, hand) rotation matrices of quaternions."""
    return np.stack([Rotation.from_quat(q).as_matrix() for q in (forearms, hands)], 1)


def forearm_direction(rot):
    """Return elbow to hand of side x (forearm, hand) rotations."""
    return rot[:, 0, :, 0] * OUT


def turn_ahead(rot):
    """Return the turns about the vertical that make each forearm point ahead."""
    v = -rot[:, 0, :, 1]
    return rot_z(-np.pi / 2 - np.arctan2(v[:, 1], v[:, 0]))


def wrist_from_shoulder(upper, fore):
    return UPPER_ARM * upper + FOREARM * fore


class Network:
    """Layer, GRU and output layers in numpy, one frame at a time; several files are seeds."""

    def __init__(self, files):
        if not files:
            raise FileNotFoundError('No upper arm model weights found in the models directory')
        seeds = []
        for path in files:
            with np.load(path) as weights:
                seeds.append(dict(weights))

        def load(name, part=''):
            weight, bias = (np.stack([s[f'{name}.{k}{part}'] for s in seeds]).astype(float)
                            for k in ('weight', 'bias'))
            return weight.transpose(0, 2, 1), bias[:, None]

        self.first = load('first.0')
        outputs = ('last',) if 'last.weight' in seeds[0] else ('last.0', 'last.2')
        self.last = [load(name) for name in outputs]
        layers = sum('weight_ih' in key for key in seeds[0])
        self.gru = [load('gru', f'_ih_l{k}') + load('gru', f'_hh_l{k}') for k in range(layers)]

    def reset(self):
        self.state = [np.zeros((1, layer[2].shape[1])) for layer in self.gru]

    def __call__(self, x):
        """Return seed x row x output for rows of input."""
        y = np.maximum(x @ self.first[0] + self.first[1], 0)
        for k, (w_in, b_in, w_state, b_state) in enumerate(self.gru):
            size = w_state.shape[1]
            a, state = y @ w_in + b_in, self.state[k]
            b = state @ w_state + b_state
            gate = 1 / (1 + np.exp(-a[..., :2 * size] - b[..., :2 * size]))
            reset, update = gate[..., :size], gate[..., size:]
            new = np.tanh(a[..., 2 * size:] + reset * b[..., 2 * size:])
            y = self.state[k] = (1 - update) * new + update * state
        for k, (weight, bias) in enumerate(self.last):
            y = (np.maximum(y, 0) if k else y) @ weight + bias
        return y


def locate_coil(points, goals, up):
    """Fit one turn and scale for both arms, and a shift and a small bend for each."""
    center = points.mean(0)
    shared_size = 3 + 1
    arm_size = 3 + 3 * 3
    position_sd, prior_sd = 0.08, 0.15

    def split(x, side):
        arm = x[shared_size:].reshape(-1, arm_size)[side]
        shift, bend = arm[:3], arm[3:]
        turn = Rotation.from_rotvec(x[:3]).as_matrix() * np.exp(x[3])
        return turn @ (np.eye(3) + bend.reshape(3, 3)), shift, bend

    def miss(x):
        places, priors = [], [x[3:shared_size]]
        for side in (0, 1):
            turn, shift, bend = split(x, side)
            place = (points[:, side] - center[side]) @ turn.T + shift
            places.append((place - goals[:, side]).ravel())
            priors += [unit(turn @ up[side]) - [0, 0, 1], bend]
        return np.concatenate([np.concatenate(places) / position_sd,
                               np.concatenate(priors) / prior_sd])

    upright, fits = Rotation.align_vectors([[0, 0, 1.0]], up[:1])[0], []
    heading_count = 6
    for heading in np.arange(heading_count) * 2 * np.pi / heading_count:
        x = np.zeros(shared_size + len(center) * arm_size)
        x[:3] = (Rotation.from_euler('z', heading) * upright).as_rotvec()
        x[shared_size:].reshape(-1, arm_size)[:, :3] = goals.mean(0)
        fits.append(least_squares(miss, x, loss='soft_l1', max_nfev=40))
    best = min(fits, key=lambda fit: fit.cost).x
    return [(c, *split(best, side)[:2]) for side, c in enumerate(center)]


class ArmEstimator:
    """Turn glove samples into arm directions of a person who faces ahead."""

    DRIFT = 0.01  # m per root second, the operator walks away from the calibration
    SHOULDER_SD = 1.5  # m
    ARM_LENGTH_SD = 0.3  # m

    def __init__(self, models):
        self.arm = Network(sorted(models.glob('upper_arm_[0-9].npz')))
        self.arm_coil = Network(sorted(models.glob('upper_arm_coil_[0-9].npz')))
        self.torso = Network([models / 'torso_heading.npz'])

    def calibrate(self, forearms, hands):
        """Take whatever the gloves read differently from the first pose as their error."""
        now = matrices(forearms, hands)
        self.turn = turn_ahead(now)
        self.zero = np.einsum('skji,smj,smn->skin', now, self.turn, START)
        self.last, self.coil_maps, self.wrist_bias = None, None, None
        self.heading = 0.0
        for network in (self.arm, self.arm_coil, self.torso):
            network.reset()

    def rotations(self, forearms, hands):
        """Return side x (forearm, hand) rotations without the error of the gloves."""
        return self.turn[:, None] @ matrices(forearms, hands) @ self.zero

    def correct_heading(self, error):
        self.turn = rot_z(-np.array(error)) @ self.turn

    def find_coil(self, points, rots, ups):
        """Locate the Coil Pro from all POSES and return the mean hand distance error (m)."""
        goal = np.array([SHOULDERS + AS_LEFT * wrist_from_shoulder(upper, fore)
                         for _, upper, fore in POSES])
        tilt = self.level_forearms(rots[:, :, 2] * OUT)
        ahead = rots[POSES.index(STRAIGHT_AHEAD)] @ tilt
        fore, up = forearm_direction(ahead[:, None]) * AS_LEFT, unit(ups.mean(0))
        turned = wrap(np.arctan2(fore[:, 1], fore[:, 0]) + np.pi / 2)
        self.correct_heading(turned * [1, -1])
        self.moved, self.cov = np.zeros(3), np.zeros((3, 3))
        rise = ((points - points.mean(0)) * up).sum(-1)
        want = goal[:, :, 2] - goal[:, :, 2].mean(0)

        def gap(p):
            return (np.linalg.norm(p[:, 0] - p[:, 1], axis=1)
                    - np.linalg.norm(goal[:, 0] - goal[:, 1], axis=1))

        def wrong(signs):
            return (((rise * signs - want) ** 2).sum()
                    + (gap(points * np.reshape(signs, (2, 1))) ** 2).sum())

        # The Coil Pro can take a hand for its mirror image: it then sinks when raised.
        signs = np.array(min(((a, b) for a in (1, -1) for b in (1, -1)), key=wrong))
        aligned = points * signs[:, None]
        self.coil_maps = [
            (sign, *fit) for sign, fit in zip(signs, locate_coil(aligned, goal, up))]
        fitted = np.array([self.wrists(p) for p in points])
        self.max_pose_error = np.linalg.norm(fitted - goal, axis=-1).max()
        return np.abs(gap(aligned)).mean()

    def level_forearms(self, up):
        """Correct the tilt left from the first pose, as nobody holds it quite level."""
        want = np.array([fore[2] for _, _, fore in POSES])[:, None]
        down = want[:, 0] == -1
        a = np.concatenate([up[:, :, 1], np.ones_like(up[down, :, 1])])
        miss = np.concatenate([want - up[:, :, 0], -up[down, :, 1]])
        tilt = rot_z(np.arctan((a * miss).sum(0) / (a * a).sum(0)))
        self.zero = self.zero @ tilt[:, None]
        return tilt

    def palms(self, forearms, hands):
        """Return finger and palm elevations (deg) and the heading between the gloves (rad)."""
        hand = self.rotations(forearms, hands)[:, 1] @ OPENXR_HAND
        palm = -hand[:, :, 1] * OUT
        heading = np.arctan2(palm[:, 1], palm[:, 0])
        return elevation(-hand[:, :, 2]), elevation(palm), wrap(heading[0] - heading[1])

    def press_palms(self, forearms, hands, wrists=None):
        """Use pressed palms to correct the hands, the headings and the Coil Pro."""
        half = self.palms(forearms, hands)[2] / 2
        self.correct_heading((half, -half))
        rot = self.rotations(forearms, hands)
        hand = rot[:, 1] @ OPENXR_HAND
        up = unit(-hand[0, :, 2] - hand[1, :, 2])
        palm = hand[1, :, 1] - hand[0, :, 1]
        palm = unit(palm - palm @ up * up)
        want = np.stack([np.stack([np.cross(n, up), -n, -up], 1) for n in (palm, -palm)])
        self.zero[:, 1] = (self.zero[:, 1] @ rot[:, 1].transpose(0, 2, 1) @ want
                           @ OPENXR_HAND.transpose(0, 2, 1))
        if self.coil_maps:
            at = self.wrists(wrists)
            self.pressed = -PALMS_WRIST_GAP * palm
            self.wrist_bias = at[0] - at[1] - self.pressed

    def wrists(self, points):
        """Return Coil Pro positions from the middle of the chest at the calibration."""
        return np.array([(sign * p - center) @ turn.T + shift
                         for p, (sign, center, turn, shift) in zip(points, self.coil_maps)])

    def fuse(self, rows, miss, sd):
        noise = sd ** 2 * np.eye(len(rows))
        gain = self.cov @ rows.T @ np.linalg.inv(rows @ self.cov @ rows.T + noise)
        self.moved, self.cov = self.moved + gain @ miss, self.cov - gain @ rows @ self.cov

    def follow_operator(self, elbows, guess, turn):
        """Move the shoulders so that the elbows stay one upper arm away from them."""
        self.cov = self.cov + np.eye(3) * self.DRIFT ** 2 / FPS
        for arm, upper in zip(elbows - SHOULDERS @ turn.T, guess):
            self.fuse(np.eye(3), arm - UPPER_ARM * upper - self.moved, self.SHOULDER_SD)
            r = arm - self.moved
            n = np.linalg.norm(r)
            if n > 0:
                self.fuse(-r[None] / n, np.array([UPPER_ARM - n]), self.ARM_LENGTH_SD)

    def match_hand_gap(self, upper, fore, apart):
        """Move both elbows until the wrists are apart as measured, more so near pressed palms."""
        def miss(gap):
            return gap - np.subtract(*(SHOULDERS + wrist_from_shoulder(upper, fore)))

        trust = np.exp(-((apart - self.pressed) ** 2).sum() / PALMS_REACH ** 2)
        apart = apart - (1 - trust) * miss(apart)
        for _ in range(3):
            upper = unit(UPPER_ARM * upper + miss(apart) / 2 * OUT)
        return upper

    def step(self, forearms, hands, points=None):
        """Return upper arm and forearm directions and hand rotations in the robot base."""
        rot = self.rotations(forearms, hands)
        coil = self.coil_maps and points is not None
        if coil:
            at = self.wrists(points)
            x = np.concatenate([rot[:, k, :, :2].ravel() for k in (0, 1)]
                               + [(at - self.moved).ravel() / POSITION_SCALE])
            self.heading = float(self.torso(x[None])[0, 0, 0])
        turn = rot_z(self.heading)
        fore_in_room, rot = forearm_direction(rot), turn.T @ rot
        fore, hand = forearm_direction(rot), rot[:, 1] @ OPENXR_HAND
        rot[1] = MIRROR @ rot[1] @ MIRROR
        last, self.last = rot if self.last is None else self.last, rot
        change = Rotation.from_matrix((rot @ last.swapaxes(2, 3)).reshape(4, 3, 3))
        rate = change.as_rotvec().reshape(2, 2, 3) * FPS / RATE_SCALE
        x = np.concatenate([rot[:, 0, :, 0]] + [
            v for k in (0, 1) for v in (rot[:, k, :, :2].reshape(2, 6), rate[:, k])], 1)
        upper = unit(unit(self.arm(x)).mean(0)) * AS_LEFT
        if coil:
            self.follow_operator(at - FOREARM * fore_in_room, upper @ turn.T, turn)
            wrist = ((at - self.moved) @ turn - SHOULDERS) * AS_LEFT
            x = np.concatenate(
                [x, wrist / POSITION_SCALE, (wrist - FOREARM * x[:, :3]) / UPPER_ARM], 1)
            upper = unit(unit(self.arm_coil(x)).mean(0)) * AS_LEFT
            if self.wrist_bias is not None:
                upper = self.match_hand_gap(
                    upper, fore, (at[0] - at[1]) @ turn - self.wrist_bias)
        return upper @ BODY_TO_BASE.T, fore @ BODY_TO_BASE.T, BODY_TO_BASE @ hand
