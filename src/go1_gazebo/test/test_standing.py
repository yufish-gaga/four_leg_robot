"""站立控制的边界测试：反馈符号、真实力矩限幅、保护锁存与安全复位。"""
import copy
from pathlib import Path
import xml.etree.ElementTree as ET

import numpy as np
import pytest
import yaml
from ament_index_python.packages import get_package_share_directory

from go1_gazebo.model import configuration, official_robot, robot_description
from go1_gazebo.standing_core import Feedback, StandingCore, rotation, settings


def controller() -> StandingCore:
    return StandingCore(official_robot(), list(configuration()['joints']), settings())


def feedback(core: StandingCore) -> Feedback:
    return Feedback(core.nominal.copy(), np.zeros(12), np.array([0., 0., core.cfg['height']]),
                    np.zeros(3), np.eye(3), np.zeros(3), np.ones(4))


def test_effort_model_has_no_position_or_fixture() -> None:
    cfg = configuration()
    cfg['command_interface'] = 'effort'
    model = ET.fromstring(robot_description(cfg, Path('effort_controllers.yaml'), False))
    assert model.find("joint[@name='test_fixture']") is None
    assert {j.get('name') for j in model.findall('ros2_control/joint/command_interface')} == {'effort'}
    for joint in model.findall('ros2_control/joint'):
        limit = float(official_robot().find(f"joint[@name='{joint.get('name')}']/limit").get('effort'))
        assert float(joint.find("command_interface/param[@name='max']").text) == limit


@pytest.mark.parametrize('filename', ['effort_controllers.yaml', 'walking_controllers.yaml'])
def test_native_limits_match_official_model(filename: str) -> None:
    # 原生循环独立限位也与官方模型交叉检查，避免 YAML 副本悄悄漂移。
    cfg = configuration()
    path = Path(get_package_share_directory('go1_gazebo'))/'config'/filename
    native = yaml.safe_load(path.read_text())['/**/joint_effort_controller']['ros__parameters']
    assert native['joints'] == list(cfg['joints'])
    for index, name in enumerate(cfg['joints']):
        limit = official_robot().find(f"joint[@name='{name}']/limit")
        assert native['lower'][index % 3] == float(limit.get('lower'))
        assert native['upper'][index % 3] == float(limit.get('upper'))
        assert native['effort_limits'][index % 3] <= float(limit.get('effort'))


def test_nominal_ik_and_smooth_rise() -> None:
    core = controller()
    state = feedback(core)
    state.q += np.tile([0., .1, -.2], 4)
    core.start(state, 1.)
    previous = core.target.copy()
    for now in np.arange(1.005, 4.01, .005):
        feedforward = core.step(state, float(now), 0.)
        assert np.max(np.abs(core.target-previous)) <= core.cfg['joint_target_speed']*.005+1e-10
        assert np.all(np.isfinite(feedforward))
        previous = core.target.copy()
    assert core.mode == 'standing'
    assert np.allclose(core.target, core.nominal)
    for model, q in zip(core.models, core.nominal.reshape(4, 3)):
        assert np.isclose(model.forward(q)[2], .02-core.cfg['height'])


def test_height_roll_pitch_feedback_restoring_signs() -> None:
    core = controller()
    level = feedback(core)
    baseline = core.support_efforts(level)
    lower = copy.deepcopy(level)
    lower.position[2] -= .02
    # 机身降低时增加支撑力，屈膝的 calf 正力矩随之增大。
    assert np.all(core.support_efforts(lower)[2::3] > baseline[2::3])
    tilted = copy.deepcopy(level)
    tilted.rotation = rotation([np.sin(.05), 0, 0, np.cos(.05)])
    torques = core.support_efforts(tilted)
    assert np.mean(torques[[2, 8]]) > np.mean(torques[[5, 11]])
    pitched = copy.deepcopy(level)
    pitched.rotation = rotation([0, np.sin(.05), 0, np.cos(.05)])
    torques = core.support_efforts(pitched)
    assert np.mean(torques[[2, 5]]) > np.mean(torques[[8, 11]])


@pytest.mark.parametrize('fault,reason', [('tilt', 'fall_tilt'), ('height', 'fall_height'),
    ('speed', 'joint_overspeed'), ('stale', 'stale_feedback'), ('gap', 'clock_jump_or_control_gap')])
def test_latched_protection(fault: str, reason: str) -> None:
    core = controller()
    state = feedback(core)
    core.start(state, 1.)
    age, now = 0., 1.005
    if fault == 'tilt':
        state.rotation = rotation([np.sin(.5), 0, 0, np.cos(.5)])
    elif fault == 'height':
        state.position[2] = .05
    elif fault == 'speed':
        state.dq[0] = 30.
    elif fault == 'stale':
        age = 1.
    elif fault == 'gap':
        now = 2.
    core.step(state, now, age)
    assert (core.mode, core.reason) == ('protected', reason)
    core.step(feedback(core), now+.005, 0.)
    assert core.mode == 'protected'


def test_feedforward_and_reset_gate() -> None:
    core = controller()
    state = feedback(core)
    core.start(state, 1.)
    # 原生插件负责最终限幅；Python 不叠加第二套 PD。
    effort = core.step(state, 1.005, 0.)
    assert np.allclose(effort, core.support_efforts(state))
    good = feedback(core)
    assert core.can_reset(good)
    good.position[2] = core.cfg['reset_height']-.001
    assert not core.can_reset(good)
    good.position[2] = core.cfg['reset_height']+.001
    assert core.can_reset(good)
    good.rotation = rotation([np.sin(.5), 0, 0, np.cos(.5)])
    assert not core.can_reset(good)
    good = feedback(core)
    good.contacts[:] = 0
    assert not core.can_reset(good)
    good.q[0] = np.nan
    with pytest.raises(ValueError):
        core.step(good, 2., 0.)


def test_contact_loss_and_clock_rewind() -> None:
    core = controller()
    state = feedback(core)
    core.start(state, 1.)
    state.contacts[:] = 0
    for now in np.arange(1.005, 1.4, .005):
        core.step(state, float(now), 0.)
    assert core.reason == 'contact_loss'
    core.start(feedback(core), 2.)
    core.step(feedback(core), 1., 0.)
    assert core.reason == 'clock_jump_or_control_gap'


def test_rise_from_joint_limit_has_no_target_jump() -> None:
    core = controller()
    state = feedback(core)
    state.q = core.limits[:, 0].copy()
    core.start(state, 1.)
    core.step(state, 1.005, 0.)
    assert np.max(np.abs(core.target-state.q)) <= core.cfg['joint_target_speed']*.005+1e-10
