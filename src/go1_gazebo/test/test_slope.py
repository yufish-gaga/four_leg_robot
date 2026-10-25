"""坡面坐标、足端几何、力锥与相对高度保护的独立边界检查。"""
import math
from pathlib import Path

import numpy as np
import pytest

from go1_gazebo.model import configuration, official_robot
from go1_gazebo.slope_core import SlopeCore, SlopeGait, friction_project, gradient, settings_slope
from go1_gazebo.slope_metrics import stance_slip
from go1_gazebo.standing_core import Feedback, settings
from go1_gazebo.terrain_config import height, layout, load_config


def core(scene: str = 'slope', angle: float = 5.) -> SlopeCore:
    cfg = load_config(Path(__file__).parents[1]/'config/terrain.yaml')
    cfg['geometry']['slope_angle_deg'] = angle
    return SlopeCore(official_robot(), list(configuration()['joints']), settings(), layout(cfg, scene))


@pytest.mark.parametrize('angle', [5., 10., 12., 18.])
def test_slope_pitch_and_landing_geometry(angle: float) -> None:
    control = core(angle=angle)
    control.path[0] = control.anchor[0] = 2.
    # 按配置的高度变化速率等待收敛；18 度坡的目标高度无法在原固定 5 s 内到达。
    target_height = height(control.terrain, 2.)+control.walking['height']
    seconds = abs(target_height-control.height_reference)/control.walking['height_rate']+5.
    for _ in range(math.ceil(seconds/.005)):
        control.surface_reference(.005)
    # 地形与姿态上限独立：18 度坡仍使用已验证的机身俯仰范围。
    expected = math.radians(min(angle, control.slope_tuning['adaptation']['maximum_body_pitch_deg']))
    assert control.pitch_reference == pytest.approx(-expected)
    assert control.body_rotation[:, 0] == pytest.approx([math.cos(expected), 0, math.sin(expected)])
    assert control.height_reference == pytest.approx(height(control.terrain, 2.)+control.walking['height'])
    feet = np.array([[2.2, -.15, .1], [2.2, .15, .1], [1.8, -.15, .1], [1.8, .15, .1]])
    gait = SlopeGait(control.walking, feet, np.array([2., 0, .4]), np.eye(3), 0., control.terrain)
    point = gait.landing(0, np.array([2., 0, .4]), .06, .06)
    normal_gap = (point[2]-height(control.terrain, point[0]))*math.cos(math.radians(angle))
    assert normal_gap == pytest.approx(control.walking['contact_height'])


def test_junction_pitch_rate_and_continuity() -> None:
    control = core(angle=10.)
    previous_pitch = 0.
    previous_height = control.height_reference
    for x in np.arange(.7, 3.3, .0003):
        control.path[0] = control.anchor[0] = x
        control.surface_reference(.005)
        assert abs(control.pitch_reference-previous_pitch) <= control.slope_tuning['adaptation']['pitch_rate']*.005+1e-12
        assert abs(control.height_reference-previous_height) <= control.walking['height_rate']*.005+1e-12
        previous_pitch, previous_height = control.pitch_reference, control.height_reference
    assert abs(control.pitch_reference) < 1e-10


@pytest.mark.parametrize('slope', [0., math.tan(math.radians(5)), math.tan(math.radians(10))])
def test_friction_cone_in_world_frame(slope: float) -> None:
    normal = np.array([-slope, 0., 1.])/math.sqrt(1+slope*slope)
    for force in (np.array([0., 0., 32.]), np.array([100., -30., 20.]), np.array([0., 0., -5.])):
        actual = friction_project(force, slope, .4, 110.)
        fz = actual@normal
        tangent = actual-fz*normal
        assert 0 <= fz <= 110.+1e-10
        assert np.linalg.norm(tangent) <= .4*fz+1e-10
    assert friction_project(np.array([0., 0., 32.]), slope, .4, 110.) == pytest.approx([0., 0., 32.])


def test_height_safety_uses_terrain_and_keeps_other_guards() -> None:
    control = core(angle=10.)
    x = 3.8
    z = height(control.terrain, x)
    state = Feedback(control.nominal.copy(), np.zeros(12), np.array([x, 0, z+.29]),
        np.zeros(3), np.eye(3), np.zeros(3), np.ones(4))
    control.mode = 'standing'
    control.safety(state, 1., .01)
    assert control.mode == 'standing' and state.position[2] > control.cfg['maximum_height']
    assert not control.can_reset(state)
    state.position[2] = z+.10
    control.safety(state, 2., .01)
    assert control.reason == 'fall_height'
    control.mode = 'standing'
    state.position[2] = z+.29
    control.safety(state, 3., .2)
    assert control.reason == 'stale_feedback'


def test_unsupported_terrain_and_parameter_range() -> None:
    with pytest.raises(ValueError):
        core('stairs')
    with pytest.raises(ValueError):
        # 超限用例跟随已配置范围，扩展到 12 度后仍必须拒绝更陡坡面。
        core(angle=settings_slope()[1]['adaptation']['maximum_slope_deg']+1.)
    with pytest.raises(ValueError):
        gradient(core().terrain, -3.)
    assert settings_slope()[0]['trot']['offsets'] == [0., .5, .5, 0.]


def test_slip_rejects_swing_and_detects_moving_support() -> None:
    cfg = settings_slope()[1]['test']
    rows = []
    for tick in range(100):
        # 第 1 足故意处于摆动，其大幅位移不能被记为支撑打滑。
        rows.append(dict(time=tick*.02, contacts=[0, 1, 1, 1], planned_contacts=[0, 1, 1, 1],
                         actual_feet=[[tick, 0, 0], [tick*.001, 0, 0], [0, 0, 0], [0, 0, 0]]))
    result = stance_slip(rows, cfg)
    assert result['per_leg'][0]['windows'] == 0
    assert result['maximum'] > .09 and result['slip_fraction'] > 0


def test_height_feedforward_tracks_required_vertical_travel_at_high_speed() -> None:
    control = core(angle=18.)
    control.path[0] = 2.; control.speed = .4
    control.height_reference = height(control.terrain, 2.)+control.walking['height']
    previous = control.height_reference
    # 18 度与 0.4 m/s 对应约 0.13 m/s 竖直速度，不可被旧 0.04 高度修正率截断。
    control.path[0] += control.speed*.005
    control.surface_advance = height(control.terrain, control.path[0])-height(control.terrain, 2.)
    control.surface_reference(.005)
    expected = height(control.terrain, control.path[0])+control.walking['height']
    assert control.height_reference == pytest.approx(expected)
    assert (control.height_reference-previous)/.005 == pytest.approx(.4*np.tan(np.deg2rad(18.)))


def test_actual_frame_slope_landing_includes_body_advance_during_swing() -> None:
    control = core(angle=18.)
    body = np.array([2., 0., height(control.terrain, 2.)+.29])
    feet = np.array([[2.188,-.15,body[2]-.27], [2.188,.15,body[2]-.27],
                     [1.812,-.15,body[2]-.27], [1.812,.15,body[2]-.27]])
    gait = SlopeGait(control.walking, feet, body, np.eye(3), 0., control.terrain)
    gait.switch(True); speed = .4
    # 与实际机身逆解配套：落脚位置包含摆腿耗时，不能只预测半个支撑周期。
    point = gait.landing(0, body, speed, speed)
    t = control.walking['trot']
    expected = feet[0, 0]+speed*t['period']*(t['duty_factor']/2+1-t['duty_factor'])
    assert point[0] == pytest.approx(expected)
