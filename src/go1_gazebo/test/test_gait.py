"""阶段 5 数学边界：相位、支撑门控、平滑落脚、刹停和速度消息。"""
from pathlib import Path

import numpy as np
import pytest
import yaml

from go1_gazebo.gait import Gait, smooth, triangle_margin
from go1_gazebo.locomotion_core import LocomotionCore, validate_settings, vertical_forces
from go1_gazebo.model import configuration, official_robot
from go1_gazebo.standing_core import Feedback, settings


def walking() -> dict:
    # 读取源码配置以允许全新工作空间先做离线边界检查。
    return yaml.safe_load((Path(__file__).parents[1]/'config/locomotion.yaml').read_text())


def planner() -> Gait:
    feet = np.array([[.188, -.15, .02], [.188, .15, .02], [-.188, -.15, .02], [-.188, .15, .02]])
    return Gait(walking(), feet, np.array([0., 0., .29]), np.eye(3), 0.)


def test_forward_stop_finishes_inflight_without_backward_capture() -> None:
    # 前偏脚型在停车时不得再新增向后整理步，但必须完成已开始的摆腿。
    gait=planner();gait.switch(True);gait.forward_stop=True;gait.last_requested=True
    gait.state='walking';gait.phase=.99
    feet=gait.feet.copy();feet[:,0]+=.06
    gait.feet=feet.copy()
    gait.update(.01,.02,0.,0.,np.array([0.,0.,.29]),0.,feet)
    assert gait.state=='standing' and not np.any(gait.active) and not np.any(gait.capture)
    assert gait.feet==pytest.approx(feet)
    gait.active[0]=True;gait.starts[0]=feet[0];gait.ends[0]=feet[0]+[.01,0.,0.]
    gait.lifted[0]=.01;gait.durations[0]=.1;gait.state='stopping'
    gait.update(.05,.04,0.,0.,np.array([0.,0.,.29]),0.,feet)
    assert gait.active[0] and gait.state=='stopping'
    gait.update(.12,.07,0.,0.,np.array([0.,0.,.29]),0.,feet)
    assert gait.state=='standing' and not np.any(gait.active)


def test_forward_stop_declines_new_rearward_swing_during_braking() -> None:
    # 速度仍大于零时，也不能因旧相位轮到某腿就把已经在前方的脚向后搬。
    gait=planner();gait.switch(True);gait.forward_stop=True;gait.phase=.99
    actual=gait.feet.copy();actual[:,0]+=.10
    gait.update(.01,.02,.01,0.,np.array([0.,0.,.29]),.01,actual)
    assert not np.any(gait.active) and not np.any(gait.capture)


@pytest.mark.parametrize('scale', [1.0, .5, .25])
def test_stop_retraction_scales_only_backward_stop_targets(scale: float) -> None:
    # 用前偏足型复现停车后收；非零指令仍须保持原步幅，不能把提速目标截断。
    stopped, moving = planner(), planner()
    for gait in (stopped, moving):
        gait.switch(True)
        gait.phase = .99
        gait.last_requested = True
        gait.stop_retraction_scale = scale
    actual = stopped.feet.copy(); actual[:, 0] += .06
    position = np.array([0., 0., .29])
    stopped.update(.01, .02, 0., 0., position, 0., actual)
    moving.update(.01, .02, .2, .2, position, .2, actual)
    legs = np.flatnonzero(stopped.active)
    assert len(legs) == 2
    assert stopped.ends[legs, 0] == pytest.approx(actual[legs, 0]-.06*scale)
    reference = planner(); reference.switch(True); reference.phase = .99
    reference.update(.01, .02, .2, .2, position, .2, actual)
    assert moving.ends == pytest.approx(reference.ends)


def test_triangle_and_crawl_transfer_gate() -> None:
    points = np.array([[0., 0.], [1., 0.], [0., 1.]])
    assert triangle_margin(np.array([.2, .2]), points) > 0
    assert triangle_margin(np.array([1., 1.]), points) < 0
    gait = planner()
    gait.state = 'starting'
    gait.phase = walking()['crawl']['transfer_seconds']
    phase = gait.phase
    gait.update(.005, .005, .02, .02, np.array([0., 0., .29]), 0., gait.feet)
    assert gait.phase == phase and not np.any(gait.active)
    gait.update(.01, .005, .02, .02, np.array([-.04, .035, .29]), 0., gait.feet)
    assert gait.phase > phase and np.array_equal(gait.active, [1, 0, 0, 0])


def test_trot_diagonals_continuity_and_stop() -> None:
    gait = planner()
    gait.switch(True)
    previous = gait.feet.copy()
    patterns = set()
    for now in np.arange(.005, 3.2, .005):
        feet = gait.update(float(now), .005, .1, .1, np.array([.1*now, 0., .29]), .1, gait.feet)
        patterns.add(tuple(gait.active))
        assert np.max(np.abs(feet-previous)) < .01
        previous = feet.copy()
    assert (True, False, False, True) in patterns
    assert (False, True, True, False) in patterns
    assert all(sum(pattern) in (0, 2) for pattern in patterns)
    for now in np.arange(3.2, 4.2, .005):
        gait.update(float(now), .005, 0., 0., np.array([.32, 0., .29]), 0., gait.feet)
    assert gait.state == 'standing' and not np.any(gait.active)
    assert np.allclose(gait.feet[:, 2], walking()['contact_height'])
    stopped = gait.feet.copy()
    assert np.array_equal(gait.update(5., .005, 0., 0., np.array([.32, 0., .29]), 0., stopped), stopped)
    assert smooth(0.) == 0 and smooth(1.) == 1


def test_force_distribution_and_switch_guard() -> None:
    gait = planner()
    arms = gait.feet-np.array([0., 0., .29])
    result = vertical_forces(arms, np.array([0., 0., 120.]), np.zeros(3))
    assert np.allclose(result, 30.)
    gait.state = 'walking'
    with pytest.raises(ValueError):
        gait.switch(True)


def test_contact_weights_preserve_wrench_and_unload_new_foot() -> None:
    arms = np.array([[.2, -.15, -.28], [.2, .15, -.28], [-.2, -.15, -.28], [-.2, .15, -.28]])
    force, moment = np.array([0., 0., 120.]), np.array([7.2, 0., 0.])
    matrix = np.vstack([np.ones(4), arms[:, 1], -arms[:, 0]])
    # 零相位新足不承重，其余三足仍满足完整垂直力和横滚/俯仰力矩。
    before = vertical_forces(arms, force, moment, np.array([0., 1., 1., 1.]))
    during = vertical_forces(arms, force, moment, np.array([.5, 1., 1., 1.]))
    assert before[0] == 0. and during[0] > 0.
    assert matrix@before == pytest.approx([120., 7.2, 0.])
    assert matrix@during == pytest.approx([120., 7.2, 0.])


def test_contact_weights_reject_empty_support() -> None:
    # 输入边界必须拒绝全零支撑，不能把除零带入力矩控制回调。
    with pytest.raises(ValueError, match='承重权重'):
        vertical_forces(np.zeros((4, 3)), np.zeros(3), np.zeros(3), np.zeros(4))


def test_crawl_shift_does_not_narrow_footprint_and_returns_after_stop() -> None:
    gait = planner()
    gait.shift[:] = [-.04, .035]
    body = np.array([-.04, .035, .29])
    target = gait.landing(0, body, 0., 0.)
    assert target[1] == pytest.approx(gait.home[0, 1])
    for now in np.arange(.005, .6, .005):
        gait.update(float(now), .005, 0., 0., body, 0., gait.feet)
    assert np.allclose(gait.shift, 0.)


@pytest.mark.parametrize('values', [[np.nan, 0., 0., 0., 0., 0.], [0., .1, 0., 0., 0., 0.], [0.]])
def test_reject_invalid_twist(values: list[float]) -> None:
    core = LocomotionCore(official_robot(), list(configuration()['joints']), settings(), walking())
    with pytest.raises(ValueError):
        core.receive(values, 1.)


def test_command_limit_timeout_and_target_rate() -> None:
    core = LocomotionCore(official_robot(), list(configuration()['joints']), settings(), walking())
    state = Feedback(core.nominal.copy(), np.zeros(12), np.array([0., 0., .32]),
                     np.zeros(3), np.eye(3), np.zeros(3), np.ones(4))
    core.start(state, 1.)
    core.mode = 'standing'
    core.receive([1., 0., 0., 0., 0., 0.], 1.)
    assert core.commanded == walking()['maximum_velocity']
    for now in np.arange(1.005, 2.5, .005):
        previous = core.target.copy()
        core.step(state, float(now), 0.)
        assert np.max(np.abs(core.target-previous)) <= walking()['joint_target_speed']*.005+1e-10
        if core.mode == 'protected':
            raise AssertionError(core.reason)
    assert core.speed == 0. and core.gait.state == 'standing'


@pytest.mark.parametrize('fault', ['period', 'duty', 'order'])
def test_invalid_gait_configuration(fault: str) -> None:
    cfg = walking()
    if fault == 'period':
        cfg['trot']['period'] = 0.
    elif fault == 'duty':
        cfg['trot']['duty_factor'] = .4
    else:
        cfg['crawl']['order'] = [0, 0, 1, 2]
    with pytest.raises(ValueError):
        validate_settings(cfg)


def test_joint_reference_does_not_chase_body_drift() -> None:
    core = LocomotionCore(official_robot(), list(configuration()['joints']), settings(), walking())
    state = Feedback(core.nominal.copy(), np.zeros(12), np.array([0., 0., .32]),
                     np.zeros(3), np.eye(3), np.zeros(3), np.ones(4))
    core.start(state, 1.)
    core.mode = 'standing'
    core.step(state, 1.005, 0.)
    previous = core.target.copy()
    state.position[0] -= .02
    # 实际机身后移、脚仍在原处时，期望关节不能跟随误差后移。
    state.q = np.concatenate([m.inverse(foot-state.position-m.origin, q)
        for m, foot, q in zip(core.models, core.gait.feet, core.nominal.reshape(4, 3))])
    core.step(state, 1.01, 0.)
    assert np.linalg.norm(core.target-previous) < .005
    assert np.linalg.norm(state.q-previous) > .01


def test_trot_keeps_stepping_during_commanded_deceleration() -> None:
    gait = planner()
    gait.switch(True)
    gait.state = 'walking'
    # 零指令不能在过滤速度尚未归零时冻结足端，否则机身减速参考会越过可达区。
    feet = gait.feet.copy()
    now = 0.
    for _ in range(120):
        now += .005
        gait.update(now, .005, .2, 0., np.array([.2*now, 0., .29]), .2, feet)
    assert np.any(np.abs(gait.feet-feet) > 1e-4)
    assert gait.state == 'stopping'


def test_speed_metrics_separate_ramp_tracking_from_steady_error() -> None:
    from go1_gazebo.locomotion_check import LocomotionCheck
    check = object.__new__(LocomotionCheck)
    check.walking, check.velocity = walking(), .3
    # 正常加速准确跟随过滤参考；稳速误差仍须单独暴露，不能被长加速段稀释。
    rows = [dict(velocity=[v, 0., 0.], filtered_velocity=v) for v in (0., .1, .2, .3)]
    result = check.speed_measurements(rows)
    assert result['tracking_speed_rmse'] == 0. and result['steady_speed_rmse'] == 0.
    rows[-1]['velocity'][0] = .4
    assert check.speed_measurements(rows)['steady_speed_rmse'] == pytest.approx(.1)


def test_stop_capture_only_completes_for_swings_started_at_zero_speed() -> None:
    gait = planner(); gait.switch(True)
    feet = gait.feet.copy(); body = np.array([0., 0., .29])
    gait.update(.005, .005, .4, .4, body, .4, feet)
    # 仍在减速时起脚的旧目标，不能冒充零速重新整理后的支撑点。
    for tick in range(1, 121):
        gait.update(.005+tick*.005, .005, .2, 0., body, .2, feet)
    assert np.all(gait.capture) and gait.state == 'stopping'
    for tick in range(121, 361):
        gait.update(.005+tick*.005, .005, 0., 0., body, 0., feet)
    assert not np.any(gait.capture) and gait.state == 'standing'


def test_new_command_cancels_pending_stop_capture() -> None:
    gait = planner(); gait.switch(True)
    # 新命令到达后继续原在途轨迹，只取消后续的停步整理计划。
    gait.capture[:] = True; gait.last_requested = False
    assert not gait.capture_stop(True)
    assert not np.any(gait.capture_active)


def test_pure_actual_frame_ik_does_not_solve_unused_unreachable_reference() -> None:
    control = LocomotionCore(official_robot(), list(configuration()['joints']), settings(), walking())
    state = Feedback(control.nominal.copy(), np.zeros(12), np.array([0., 0., .32]),
                     np.zeros(3), np.eye(3), np.zeros(3), np.ones(4))
    control.start(state, 0.); control.initialize_gait(state, 0.)
    # 权重为一时，距离很远的期望机身不是求解目标，不能让其无用 IK 提前抛异常。
    control.set_targets(control.world_feet(state), np.array([10., 0., .32]), np.eye(3),
                        .005, state, np.ones(4))
    assert control.target == pytest.approx(control.nominal)


def test_landing_ik_blend_uses_existing_double_support_interval() -> None:
    gait = planner(); gait.switch(True)
    assert np.all(gait.ik_weights(0.) == 0.)
    # 尚未摆过的支撑腿必须保持原位置控制；落脚腿才在双支撑相位内渐变。
    gait.has_swung[0] = True; gait.lifted[0] = 1.; gait.durations[0] = .15
    blend = gait.cfg['trot']['period']*(gait.cfg['trot']['duty_factor']-.5)
    assert gait.ik_weights(1.15)[0] == pytest.approx(1.)
    assert gait.ik_weights(1.15+blend/2)[0] == pytest.approx(.5)
    assert gait.ik_weights(1.15+blend)[0] == pytest.approx(0.)


def test_trot_load_transition_uses_phase_and_preserves_total_support() -> None:
    gait = planner(); gait.switch(True); gait.state = 'walking'
    assert np.all(gait.load_weights() == 1.)
    gait.has_swung[:] = True
    # 所有相位都保留正总权重，摆腿不承重；两个对角支撑组在已有重叠区连续交接。
    for phase in np.linspace(0., 1., 201, endpoint=False):
        gait.phase = phase
        local = (phase+np.array(gait.cfg['trot']['offsets'])) % 1.
        gait.active = local < 1-gait.cfg['trot']['duty_factor']
        weights = gait.load_weights()
        assert np.all(weights >= 0.) and np.all(weights <= 1.)
        assert np.all(weights[gait.active] == 0.)
        assert np.sum(weights) == pytest.approx(2.)
