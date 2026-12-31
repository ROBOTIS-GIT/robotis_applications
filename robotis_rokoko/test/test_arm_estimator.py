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

"""Test the arm estimator with a perfect operator."""

from pathlib import Path

import numpy as np
from robotis_rokoko import arm_estimator as ae
from scipy.spatial.transform import Rotation

MODELS = Path(__file__).parents[1] / 'models'
COIL = Rotation.from_euler('zyx', [70, 20, -30], degrees=True)
AHEAD = [1, 0, 0]


def quats(fore):
    """Return left and right forearm quaternions that point along a left direction."""
    turn = Rotation.align_vectors([fore], [(0, -1, 0)])[0].as_matrix()
    return Rotation.from_matrix(ae.both(turn @ ae.START[0])).as_quat()


def calibrated(poses=ae.POSES):
    """Return an estimator that went through all poses."""
    estimator, samples = ae.ArmEstimator(MODELS), []
    start = quats(ae.POSES[0][2])
    estimator.calibrate(start, start)
    for _, upper, fore in poses:
        rot = estimator.rotations(quats(fore), quats(fore))
        samples.append((points(upper, fore), rot[:, 0], np.tile(COIL.apply([0, 0, 1]), (2, 1))))
    error = estimator.find_coil(*(np.array(v) for v in zip(*samples)))
    return estimator, error


def wrists(upper, fore):
    """Return where the wrists are from the middle of the chest."""
    return ae.SHOULDERS + ae.AS_LEFT * ae.wrist_from_shoulder(upper, fore)


def points(upper, fore):
    """Return where the Coil Pro sees the wrists."""
    return COIL.apply(wrists(upper, fore)) + [1.0, 0.2, -0.3]


def test_forearms_point_ahead_without_coil():
    """The first pose gives forearms that point ahead."""
    estimator, start = ae.ArmEstimator(MODELS), quats(ae.POSES[0][2])
    estimator.calibrate(start, start)
    _, fore, _ = estimator.step(start, start)
    np.testing.assert_allclose(fore, [AHEAD, AHEAD], atol=1e-6)


def test_coil_pro_is_found():
    """The Coil Pro is located wherever it stands."""
    estimator, error = calibrated()
    assert error < 0.01
    assert estimator.max_pose_error < 0.01
    _, upper, fore = ae.POSES[2]
    np.testing.assert_allclose(
        estimator.wrists(points(upper, fore)), wrists(upper, fore), atol=0.02)


def test_arms_straight_ahead():
    """Arms held straight ahead come out within 20 deg."""
    estimator, _ = calibrated()
    _, upper, fore = ae.POSES[2]
    for _ in range(3 * ae.FPS):
        out, _, _ = estimator.step(quats(fore), quats(fore), points(upper, fore))
    assert (out @ AHEAD > np.cos(np.radians(20))).all()


def test_repeated_start_pose_instead_of_t_pose():
    """A single bad pose can pass the mean hand distance check."""
    estimator, error = calibrated(ae.POSES[:-1] + ae.POSES[:1])
    assert error < 0.5
    assert estimator.max_pose_error >= ae.UPPER_ARM + ae.FOREARM


def test_network_uses_layer_names(tmp_path):
    """Reordering the model archive must not reorder the network."""
    path = MODELS / 'upper_arm_0.npz'
    reordered = tmp_path / path.name
    with np.load(path) as weights:
        np.savez(reordered, **{key: weights[key] for key in reversed(weights.files)})
    original, saved = ae.Network([path]), ae.Network([reordered])
    original.reset()
    saved.reset()
    x = np.zeros((2, 21))
    np.testing.assert_array_equal(original(x), saved(x))
