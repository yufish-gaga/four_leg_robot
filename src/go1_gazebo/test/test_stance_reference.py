"""用真实失稳前一帧复现支撑 IK 在实测姿态下向上收脚的几何误差。"""
import json
from pathlib import Path

import numpy as np
import pytest

from go1_gazebo.slope_core import pitch_rotation
from go1_gazebo.stance_reference import grounded_stance
from test_stairs import gait_fixture


def test_recorded_support_foot_height_is_corrected_without_changing_swing() -> None:
    c, state = gait_fixture()
    data = json.loads((Path(__file__).parent/'data/stair_pre_loss.json').read_text())
    state.position[:] = data['position']
    q = np.array(data['q']).reshape(4, 3)
    local = np.array([m.origin+m.forward(a) for m, a in zip(c.models, q)])
    feet = np.array(data['actual_feet'])
    u, _, vt = np.linalg.svd((local-local.mean(0)).T@(feet-feet.mean(0)))
    state.rotation[:] = vt.T@u.T
    body, rotation = np.array(data['body_reference']), pitch_rotation(data['pitch_reference'])
    planned = np.array(data['desired_feet'])
    weights = np.array([0., 1., 0., 0.])
    transform = state.rotation@rotation.T
    original = state.position+(planned-body)@transform.T
    assert original[2, 2]-planned[2, 2] > .004
    corrected = grounded_stance(planned, body, rotation, state, weights, 1., .015)
    result = state.position+(corrected-body)@transform.T
    # 公共高度误差不能一起抵消，否则支撑 PD 不再帮助恢复机身高度。
    assert result[2, 2] == pytest.approx(planned[2, 2]+state.position[2]-body[2])
    assert corrected[:, :2] == pytest.approx(planned[:, :2])
    assert corrected[1] == pytest.approx(planned[1])
    assert grounded_stance(planned, body, rotation, state, weights, 0., .015) == pytest.approx(planned)


def test_correction_is_bounded_and_never_pulls_a_support_up() -> None:
    c, state = gait_fixture()
    feet = c.world_feet(state)
    body = state.position.copy()
    state.rotation[:] = pitch_rotation(.2)
    corrected = grounded_stance(feet, body, np.eye(3), state, np.zeros(4), .5, .003)
    change = corrected[:, 2]-feet[:, 2]
    assert np.max(change) <= 0.
    assert np.min(change) == pytest.approx(-.0015)
    assert np.all(change >= -.0015-1e-12)


def test_common_height_error_keeps_original_stance_restoring_action() -> None:
    c, state = gait_fixture()
    feet = c.world_feet(state)
    # 无姿态误差时，机身偏高或偏低都不改变原 IK 目标。
    for error in (-.03, .03):
        body = state.position.copy()
        body[2] += error
        corrected = grounded_stance(feet, body, state.rotation, state, np.zeros(4), 1., .015)
        assert corrected == pytest.approx(feet)
