"""台阶落脚、全身质量、越障路径和接触故障边界。"""
from pathlib import Path

import numpy as np
import pytest

from go1_gazebo.gait import triangle_margin
from go1_gazebo.model import configuration, official_robot
from go1_gazebo.stairs_core import StairsCore
from go1_gazebo.stairs_geometry import clearance_timing, safe_landing, support_target, swing_point
from go1_gazebo.standing_core import Feedback, settings
from go1_gazebo.terrain_config import layout, load_config


def core(count: int = 3) -> StairsCore:
    cfg = load_config(Path(__file__).parents[1]/'config/terrain.yaml')
    cfg['geometry']['step_count'] = count
    return StairsCore(official_robot(), list(configuration()['joints']), settings(), layout(cfg, 'stairs'))


def gait_fixture() -> tuple[StairsCore, Feedback]:
    control = core()
    state = Feedback(control.nominal.copy(), np.zeros(12), np.array([0., 0., .32]),
        np.zeros(3), np.eye(3), np.zeros(3), np.ones(4))
    control.start(state, 0.)
    control.initialize_gait(state, 0.)
    return control, state


def test_foothold_clamps_edges_and_cannot_skip_a_step() -> None:
    c = core()
    for x in np.linspace(.85, 1.28, 100):
        p = safe_landing(c.terrain, np.array([.90, -.15, .02]), np.array([x, -.15, 0.]), .22)
        assert p[0] <= .94+1e-9 or p[0] >= 1.06-1e-9
        assert p[0] <= 1.12+1e-9
    with pytest.raises(ValueError, match='no_safe'):
        safe_landing(c.terrain, np.array([3.5, 0., .1]), np.array([3.8, 0., .1]), .01)


def test_swing_does_not_cross_riser_below_clearance() -> None:
    c = core()
    start, end = np.array([.93, -.15, .02]), np.array([1.07, -.15, .048])
    cfg = c.stairs_tuning['planning']
    timing = clearance_timing(c.terrain, start, end, cfg)
    points = np.array([swing_point(start, end, p, .095, cfg, timing) for p in np.linspace(0, 1, 1001)])
    # 足球及跟踪余量覆盖立面的全过程仍保持原峰高，水平推进在峰高处不全停。
    padding = c.terrain['config']['robot']['foot_radius']+cfg['foothold_tracking_margin']
    assert points[np.abs(points[:, 0]-1.) < padding, 2] == pytest.approx(.095)
    assert np.all(np.diff(points[350:700, 0]) > 0.)
    assert points[0] == pytest.approx(start) and points[-1] == pytest.approx(end)


def test_com_includes_all_masses_and_changes_with_leg_angles() -> None:
    c = core()
    assert sum(m for _, m, _ in c.mass_model.masses) == pytest.approx(c.mass)
    com = c.mass_model.center(c.nominal)
    changed = c.nominal.copy(); changed[1] += .2
    assert np.linalg.norm(c.mass_model.center(changed)-com) > .0001
    assert abs(com[1]) < .001 and np.linalg.norm(com) < .1


def test_support_projection_has_actual_margin() -> None:
    vertices = np.array([[.2, .15], [-.2, .15], [-.2, -.15]])
    target = support_target(np.array([.05, 0.]), vertices, .025)
    assert triangle_margin(target, vertices) >= .025-1e-8


def test_direct_support_projection_matches_bisection() -> None:
    # 随机位置、腿序及旋转下与原二分算法比较，优化不得改变安全区域或投影方向。
    rng = np.random.default_rng(42)
    base = np.array([[.2, .15], [-.2, .15], [-.2, -.15]])
    for _ in range(100):
        angle = rng.uniform(-np.pi, np.pi)
        rotation = np.array([[np.cos(angle), -np.sin(angle)], [np.sin(angle), np.cos(angle)]])
        vertices = (base@rotation.T+rng.uniform(-1., 1., 2))[rng.permutation(3)]
        point = vertices.mean(axis=0)+rng.uniform(-.5, .5, 2)
        center = vertices.mean(axis=0)
        low, high = 0., 1.
        for _ in range(24):
            middle = (low+high)/2
            if triangle_margin(point+middle*(center-point), vertices) >= .025:
                high = middle
            else:
                low = middle
        result = support_target(point, vertices, .025)
        assert result == pytest.approx(point+high*(center-point), abs=1e-7)
        assert triangle_margin(result, vertices) >= .025-1e-12
    with pytest.raises(ValueError, match='support_triangle'):
        support_target(np.zeros(2), base*.01, .025)


def test_lift_waits_for_com_then_contact_confirms_landing() -> None:
    c, state = gait_fixture(); g = c.gait; actual = c.world_feet(state)
    g.margin, g.elapsed = -.01, 1.
    g.transfer(1., .005, .018, True, actual)
    assert not np.any(g.active) and g.blocked
    g.margin = .03
    g.com[:2] = np.mean(np.delete(actual[:, :2], g.leg, axis=0), axis=0)
    g.support_stable = c.stairs_tuning['planning']['support_stable_seconds']
    g.transfer(1.005, .005, .018, True, actual)
    assert g.active[g.leg] and g.event['kind'] == 'lift'
    g.elapsed = c.walking['crawl']['swing_seconds']-.005
    actual[g.leg] = g.ends[g.leg]
    g.swing(2., .005, actual)
    assert not np.any(g.active) and g.event['kind'] == 'touchdown'


@pytest.mark.parametrize('failure', ['kick', 'miss', 'support'])
def test_contact_faults_latch_instead_of_ignoring(failure: str) -> None:
    c, state = gait_fixture(); g = c.gait; actual = c.world_feet(state)
    g.margin = .02; g.begin_swing(0., .018, actual)
    if failure == 'kick':
        g.elapsed = .2
        match = 'kick_or_early_contact'
    elif failure == 'miss':
        g.contacts[g.leg] = 0.; g.elapsed = 2.
        match = 'missed_touchdown'
    else:
        g.contacts[:] = 0.; g.support_lost = 1.
        match = 'support_contact_loss'
    with pytest.raises(ValueError, match=match):
        g.swing(2., .005, actual)


def test_stairs_rejects_trot_reverse_and_high_step() -> None:
    c, _ = gait_fixture()
    with pytest.raises(ValueError): c.gait.switch(True)
    with pytest.raises(ValueError): c.receive([-.01, 0., 0., 0., 0., 0.], 1.)
    c.terrain['config']['geometry']['step_height'] = .05
    with pytest.raises(ValueError):
        StairsCore(official_robot(), list(configuration()['joints']), settings(), c.terrain)


def test_configured_stair_count_limit_is_enforced() -> None:
    # 接受已配置的六级范围，超过一级仍需在启动边界拒绝。
    maximum = core().stairs_tuning['planning']['maximum_step_count']
    assert core(maximum).terrain['config']['geometry']['step_count'] == maximum
    with pytest.raises(ValueError, match='范围'):
        core(maximum+1)


def test_node_telemetry_keeps_fixed_fields_before_gait() -> None:
    from go1_gazebo.stairs_node import StairsNode
    node = object.__new__(StairsNode)
    node.core = core(); node.contact_messages = {}; node.cfg = configuration(); node.collision_events = []
    state = Feedback(node.core.nominal.copy(), np.zeros(12), np.array([0., 0., .32]),
        np.zeros(3), np.eye(3), np.zeros(3), np.ones(4))
    values = node.telemetry_fields(state)
    assert values['stairs_stage'] == 'rising' and values['collision_count'] == 0
    node.core.start(state, 0.); node.core.initialize_gait(state, 0.)
    assert values.keys() == node.telemetry_fields(state).keys()


def test_safe_early_touchdown_finishes_without_waiting_full_phase() -> None:
    c, state = gait_fixture(); g = c.gait; actual = c.world_feet(state)
    g.margin = .02; g.begin_swing(0., .018, actual)
    g.elapsed = .85*c.walking['crawl']['swing_seconds']
    actual[g.leg] = g.ends[g.leg]
    g.swing(1., .005, actual)
    assert g.stage == 'settle' and g.early_count == 1


def test_shift_uses_actual_com_and_does_not_lift_on_missing_support() -> None:
    c, state = gait_fixture(); g = c.gait; actual = c.world_feet(state)
    g.margin, g.elapsed = .03, 1.
    g.contacts[1] = 0.
    g.transfer(1., .005, .018, True, actual)
    assert g.blocked and g.lift_count == 0
    g.waiting = c.stairs_tuning['planning']['transfer_timeout']
    with pytest.raises(ValueError, match='com_transfer_timeout'):
        g.transfer(2., .005, .018, True, actual)


def test_nonfoot_collision_callback_records_and_protects() -> None:
    from types import SimpleNamespace
    from ros_gz_interfaces.msg import Contacts, Contact
    from go1_gazebo.stairs_node import StairsNode
    node = object.__new__(StairsNode); node.core = core(); node.core.mode = 'standing'
    node.cfg = configuration(); node.collision_events = []
    node.get_clock = lambda: SimpleNamespace(now=lambda: SimpleNamespace(nanoseconds=1000000000))
    node.get_logger = lambda: SimpleNamespace(error=lambda message: None)
    msg = Contacts(); msg.header.stamp.sec = 1
    pair = Contact(); pair.collision1.name = 'go1::base::collision'
    pair.collision2.name = 'terrain_step_1::surface::collision'; msg.contacts.append(pair)
    node.on_collision(msg, 'trunk')
    assert node.core.mode == 'protected' and 'trunk' in node.core.reason
    assert node.collision_events[0]['pairs'][0][1].startswith('terrain_step_')


def test_metrics_uses_actual_foot_and_mass_center() -> None:
    import json
    from go1_gazebo.stairs_check import stair_metrics
    c, state = gait_fixture()
    feet = c.world_feet(state).tolist()
    event = dict(id=1, kind='touchdown', leg=0, actual=[.97, -.15, .02], target=[.93, -.15, .02])
    row = dict(event_id=1, stair_event=json.dumps(event), planned_contacts=[0, 1, 1, 1],
        actual_feet=feet, com=[.2, -.2, .3], collision_count=0, tilt=0., angles=[0., 0.],
        position=[0., 0., .32], height_reference=.32, time=1.)
    m = stair_metrics([row], c.terrain)
    assert m['minimum_swing_margin'] < 0.
    assert m['minimum_edge_clearance'] == pytest.approx(.01)
    assert m['maximum_landing_error'] == pytest.approx(.04)
    assert m['minimum_riser_clearance'] < 0.


def test_contact_sensor_references_survive_sdf_conversion() -> None:
    import subprocess
    import tempfile
    import xml.etree.ElementTree as ET
    from go1_gazebo.model import robot_description
    cfg = configuration(); cfg['collision_monitor'] = True
    with tempfile.TemporaryDirectory() as folder:
        path = Path(folder)/'robot.urdf'
        path.write_text(robot_description(cfg, Path('controllers.yaml'), False))
        result = subprocess.run(['ign', 'sdf', '-p', str(path)], capture_output=True, text=True, check=True)
        sdf = ET.fromstring(result.stdout)
    sensors = []
    for link in sdf.findall('model/link'):
        names = {c.get('name') for c in link.findall('collision')}
        for sensor in link.findall("sensor[@type='contact']"):
            assert sensor.find('contact/collision').text in names
            sensors.append(sensor)
    assert len(sensors) == 13 and not result.stderr.strip()


def test_zero_command_waits_for_reference_deceleration() -> None:
    c, state = gait_fixture(); g = c.gait; actual = c.world_feet(state)
    g.state = 'walking'
    g.transfer(1., .005, .018, False, actual)
    assert g.state == 'stopping'
    g.transfer(2., .005, 0., False, actual)
    assert g.state == 'standing'


def test_lift_requires_stable_predicted_support_and_restarts_loss_window() -> None:
    c, state = gait_fixture(); g = c.gait; actual = c.world_feet(state)
    g.elapsed, g.margin = 1., .04
    g.com[:2] = np.mean(np.delete(actual[:, :2], g.leg, axis=0), axis=0)
    g.velocity[:] = [2., 2.]
    g.transfer(1., .01, .018, True, actual)
    assert g.support_stable == 0. and not np.any(g.active)
    g.velocity[:] = 0.
    g.transfer(1.01, .01, .018, True, actual)
    assert g.support_stable == pytest.approx(.01) and not np.any(g.active)
    g.contacts[1] = 0.
    g.transfer(1.02, .01, .018, True, actual)
    assert g.support_stable == 0.
    g.contacts[:] = 1.; g.support_lost = .14
    for i in range(16):
        g.transfer(1.03+i*.01, .01, .018, True, actual)
        if np.any(g.active):
            break
    assert np.any(g.active) and g.support_lost == 0.
