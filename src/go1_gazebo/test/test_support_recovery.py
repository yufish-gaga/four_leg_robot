"""复现新足已接地、旧支撑缺接触：恢复力矩必须作用于真正离地的腿。"""
import numpy as np
import pytest

from go1_gazebo.support_recovery import recovery_pressures
from test_stairs import gait_fixture


def test_old_support_recovers_even_while_new_foot_has_continuous_contact() -> None:
    c, state = gait_fixture()
    g, p = c.gait, c.stairs_tuning['planning']
    p['support_recovery_force'] = 6.
    g.stage, g.leg, g.touchdown_stable = 'settle', 1, .2
    state.contacts[:] = [1., 1., 1., 0.]
    for _ in range(25):
        c.foot_forces[:] = 0.
        extra = c.recover_support(state)
    assert c.foot_forces[:, 2] == pytest.approx([0., 0., 0., 6.])
    assert np.all(extra[:9] == 0.)
    assert extra[9:] == pytest.approx(-c.models[3].jacobian(state.q[9:]).T@(state.rotation.T@np.array([0., 0., 6.])))
    state.contacts[3] = 1.
    for _ in range(25):
        c.foot_forces[:] = 0.
        extra = c.recover_support(state)
    assert np.allclose(extra, 0.)


def test_swing_exclusion_rate_and_force_limits() -> None:
    previous = np.zeros(4)
    for _ in range(30):
        actual = recovery_pressures(previous, np.zeros(4), np.array([True, False, False, False]),
            np.array([0., 109., 0., 0.]), .005, 6., 60., 110.)
        assert np.max(np.abs(actual-previous)) <= .3+1e-12
        assert actual[0] == 0. and actual[1] <= 1.
        assert np.all(actual <= 6.)
        previous = actual
    assert actual == pytest.approx([0., 1., 6., 6.])
