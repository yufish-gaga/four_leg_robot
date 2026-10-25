"""三足承重几何约束用例；运动验收在 Gazebo 中执行。"""
import numpy as np

from go1_gazebo.gait import triangle_margin
from go1_gazebo.locomotion_core import vertical_forces
from go1_gazebo.stairs_core import supported_moment
from test_stairs import gait_fixture


def test_moment_keeps_three_positive_loads() -> None:
    # 使用已有余量检查，约束不可实现的力矩后仍须保持合力。
    arms = np.array([[.2, -.1, -.3], [.2, .1, -.3], [-.2, -.1, -.3]])
    force = np.array([2., -3., 128.])
    moment = supported_moment(arms, force, np.array([20., 30., 1.]), .015)
    fz = vertical_forces(arms, force, moment)
    cop = np.sum(arms[:, :2]*fz[:, None], axis=0)/np.sum(fz)
    assert np.all(fz > 0.)
    assert abs(np.sum(fz)-force[2]) < 1e-8
    assert triangle_margin(cop, arms[:, :2]) >= .015-1e-8
    assert moment[2] == 1.


def test_feasible_moment_and_other_support_counts() -> None:
    # 可行压力中心的力矩不变，四足与双足不套用三角形约束。
    arms = np.array([[.2, -.1, -.3], [.2, .1, -.3], [-.2, -.1, -.3]])
    force = np.array([0., 0., 128.])
    cop = arms[:, :2].mean(axis=0)
    moment = np.array([cop[1]*force[2], -cop[0]*force[2], 0.])
    assert np.allclose(supported_moment(arms, force, moment, .015), moment)
    for subset in (arms[:2], np.vstack([arms, [-.2, .1, -.3]])):
        assert np.array_equal(supported_moment(subset, force, moment, .015), moment)


def test_initial_touchdown_keeps_old_support_loads() -> None:
    # 新足近零承重时，真实四腿分配仍须保持旧三足正压力及竖直合力。
    control, state = gait_fixture()
    control.com = state.position+control.mass_model.center(state.q)
    control.gait.stage, control.gait.leg = 'settle', 1
    control.gait.active[:] = False
    force, moment = np.array([2., -3., 128.]), np.array([20., 30., 1.])
    for elapsed in (0., .005, .05):
        control.gait.landing_stable = elapsed
        control.distribute(state, force, moment)
        loads = control.foot_forces[:, 2]
        assert np.all(np.delete(loads, control.gait.leg) > 0.)
        assert abs(np.sum(loads)-force[2]) < 1e-8
