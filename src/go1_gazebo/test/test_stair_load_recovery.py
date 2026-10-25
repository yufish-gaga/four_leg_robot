"""复现真实日志中旧支撑足短暂离地导致新落脚足永久不承重的问题。"""
import numpy as np
import pytest

from test_stairs import gait_fixture


def test_landed_foot_gains_load_even_when_an_old_support_is_missing() -> None:
    c, state = gait_fixture()
    g = c.gait
    g.stage, g.state, g.leg = 'settle', 'walking', 1
    g.contacts[:] = [1., 1., 0., 1.]
    actual = c.world_feet(state)
    force, moment = np.array([0., 0., 128.]), np.zeros(3)
    c.com = state.position+c.mass_model.center(state.q)
    # 与用户日志相同：左前脚已落地、右后脚缺接触，仍不可迈下一腿。
    loads = []
    for i in range(24):
        g.update(1.+i*.005, .005, .048, .048, state.position, 0., actual)
        c.distribute(state, force, moment)
        loads.append(c.foot_forces[1, 2])
    assert loads[-1] > 10.
    assert g.landing_stable == 0. and g.lift_count == 0
    assert g.stage == 'settle' and g.leg == 1


def test_new_foot_contact_loss_restarts_its_own_load_blend() -> None:
    c, state = gait_fixture()
    g = c.gait
    g.stage, g.state = 'settle', 'walking'
    actual = c.world_feet(state)
    # 旧足掉线只重置四足稳定计时；新足掉线才重置自身承重计时。
    for i in range(10):
        g.update(1.+i*.005, .005, .048, .048, state.position, 0., actual)
    assert g.touchdown_stable == pytest.approx(.05)
    g.contacts[(g.leg+1) % 4] = 0.
    g.update(1.05, .005, .048, .048, state.position, 0., actual)
    assert g.landing_stable == 0.
    assert g.touchdown_stable == pytest.approx(.055)
    g.contacts[g.leg] = 0.
    g.update(1.055, .005, .048, .048, state.position, 0., actual)
    assert g.touchdown_stable == 0.
