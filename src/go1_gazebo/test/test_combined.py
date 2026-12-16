"""组合几何、支撑门控、规划状态连续交接和自动终点停止。"""
import copy
import json
from pathlib import Path

import numpy as np
import pytest
import yaml

from go1_gazebo.combined_core import CombinedCore
from go1_gazebo.combined_node import CombinedNode
from go1_gazebo.combined_route import CombinedRoute, region, settings_combined
from go1_gazebo.model import configuration, official_robot
from go1_gazebo.stairs_gait import StairsGait
from go1_gazebo.standing_core import Feedback, settings
from go1_gazebo.terrain_config import height, layout, load_config


def data() -> dict:
    return layout(load_config(Path(__file__).parents[1]/'config/combined_terrain.yaml'), 'combined')


def core() -> CombinedCore:
    return CombinedCore(official_robot(), list(configuration()['joints']), settings(), data())


def test_combined_uses_its_own_stair_profile() -> None:
    from go1_gazebo.stairs_core import settings_stairs
    # 防止组合控制器误用独立起步档；验证的是场景选择，两个档位共用原硬安全门限。
    control = core()
    walking, tuning = settings_stairs('combined_stairs.yaml')
    independent, other = settings_stairs()
    assert control.stairs_walking == walking and control.stairs_tuning == tuning
    assert walking['body_kd'] != independent['body_kd']
    # 组合档允许更严格的规划余量，连续接触门控和实际运动验收不得放宽。
    assert tuning['planning']['support_margin'] >= other['planning']['support_margin']
    for key in ('minimum_lift_margin', 'minimum_swing_margin', 'maximum_roll', 'maximum_tilt'):
        assert tuning['test'][key] == other['test'][key]
    for key in ('support_stable_seconds', 'support_loss_timeout'):
        assert tuning['planning'][key] == other['planning'][key]


def test_acceptance_request_covers_route_speed(tmp_path: Path, monkeypatch: pytest.MonkeyPatch) -> None:
    from go1_gazebo import combined_route
    # 路线升速而请求未同步时必须在启动前拒绝，不能用低速成功冒充提速成功。
    cfg=copy.deepcopy(settings_combined())
    cfg['route']['flat_velocity']=cfg['test']['velocity']+.04
    (tmp_path/'config').mkdir()
    (tmp_path/'config/combined.yaml').write_text(yaml.safe_dump(cfg))
    monkeypatch.setattr(combined_route, 'get_package_share_directory', lambda _:str(tmp_path))
    with pytest.raises(ValueError,match='速度请求'):
        settings_combined()


def state(control: CombinedCore, x: float = 0.) -> Feedback:
    return Feedback(control.nominal.copy(), np.zeros(12), np.array([x, 0., height(control.terrain, x)+.32]),
        np.zeros(3), np.eye(3), np.zeros(3), np.ones(4))


def test_composed_geometry_is_elevated_and_has_one_start_goal() -> None:
    d = data(); segments = d['segments']
    # 默认阶数和坡度提升后，仍独立核对整条剖面的名称、接缝和累计高度。
    g = d['config']['geometry']
    assert [s['name'] for s in segments] == ['approach', 'ramp', 'transfer']+[
        f'step_{i+1}' for i in range(g['step_count'])]+['platform']
    assert all(a['x1'] == pytest.approx(b['x0']) for a, b in zip(segments, segments[1:]))
    assert segments[3]['z0']-segments[2]['z1'] == pytest.approx(.03)
    assert segments[-1]['z0'] == pytest.approx(g['slope_length']*np.sin(np.deg2rad(g['slope_angle_deg']))+g['step_count']*g['step_height'])
    assert d['start'] == [0., 0.] and d['finish'][0] > 6.
    assert region(d, segments[2]['x0']+.1) == 'transfer'


def test_existing_worlds_are_unchanged_by_composition() -> None:
    from go1_gazebo.terrain import generate
    for scene, old in [('flat','released_flat'), ('slope','final_slope'), ('stairs','final_stairs')]:
        folder = Path(__file__).parents[3]/'docs/logs/stage6'/old
        if folder.exists():
            assert generate(load_config(folder/'terrain.yaml'), scene, True)[0] == (folder/'world.sdf').read_text()


@pytest.mark.parametrize('missing', ['contact', 'motion', 'foot', 'speed'])
def test_transfer_does_not_switch_without_all_safety_conditions(missing: str) -> None:
    c = core(); r = c.route; x = r.ramp['x1']+.7
    r.stage, r.entered = 'transfer_brake', 0.
    feet = np.array([[x+.2,-.15,0.], [x+.2,.15,0.], [x-.2,-.15,0.], [x-.2,.15,0.]])
    contacts=np.ones(4); quiet=True; velocity=np.zeros(3)
    if missing == 'contact':contacts[0]=0.
    if missing == 'motion':quiet=False
    if missing == 'foot':feet[2,0]=r.ramp['x1']-.1
    if missing == 'speed':velocity[0]=.03
    for t in (1.,2.,3.):
        limit, change = r.update(t,np.array([x,0,0]),velocity,contacts,feet,quiet,True)
        assert limit == 0. and change is None and r.stage == 'transfer_brake'
    with pytest.raises(ValueError,match='transfer_timeout'):
        r.update(20.,np.array([x,0,0]),velocity,contacts,feet,quiet,True)


@pytest.mark.parametrize('entry_scale', [1.0, .25])
def test_transition_preserves_targets_foot_anchors_and_elevated_height(entry_scale: float) -> None:
    c=core(); s=state(c); c.start(s,0.); c.initialize_gait(s,0.)
    c.combined_tuning['route']['entry_stop_retraction_scale'] = entry_scale
    c.gait.switch(True)
    x=c.route.ramp['x1']+.7; s=state(c,x)
    c.path=s.position.copy(); c.anchor=s.position.copy(); c.height_reference=s.position[2]
    c.gait.feet=c.world_feet(s)
    # 模拟少收脚留下的前偏；交接帧足端和关节参考不能为恢复中性足型而跳变。
    if entry_scale < 1.0:
        c.gait.feet[:, 0] += .04
    before=c.target.copy(); velocity=c.target_velocity.copy()
    feet=c.gait.feet.copy(); c.handoff('crawl',s,10.)
    assert isinstance(c.gait,StairsGait) and c.gait.feet == pytest.approx(feet)
    assert c.target == pytest.approx(before) and c.target_velocity == pytest.approx(velocity)
    assert c.height_reference == s.position[2] and c.activations == 1
    assert c.handoffs[-1]['foot_reference_jump'] == 0.
    if entry_scale < 1.0:
        assert c.gait.home == pytest.approx(c.trot_home)
    assert all(v['name'] not in ('approach','ramp') for v in c.gait.data['segments'])


def test_automatic_goal_is_latched_despite_positive_request() -> None:
    c=core(); r=c.route; r.stage='finish'
    p=np.array([r.data['finish'][0],0.,1.]); feet=np.tile(p,(4,1))
    assert r.update(1.,p,np.zeros(3),np.ones(4),feet,True,True) == (0.,None)
    r.update(3.,p,np.zeros(3),np.ones(4),feet,True,True)
    assert r.stage == 'finished'
    assert r.update(9.,p,np.zeros(3),np.ones(4),feet,True,True) == (0.,None)


def test_combined_telemetry_has_fixed_fields_and_manual_switch_is_rejected() -> None:
    from std_srvs.srv import SetBool
    n=object.__new__(CombinedNode); n.core=core(); n.cfg=configuration(); n.contact_messages={}; n.collision_events=[]
    s=state(n.core); before=n.telemetry_fields(s)
    n.core.start(s,0.); n.core.initialize_gait(s,0.)
    assert before.keys() == n.telemetry_fields(s).keys()
    assert json.loads(json.dumps(before))['route_stage'] == 'ready'
    response=n.select_gait(SetBool.Request(data=True),SetBool.Response())
    assert not response.success


def test_short_platform_or_unverified_difficulty_is_rejected() -> None:
    d=data(); cfg=copy.deepcopy(settings_combined()['route']); cfg['switch_from_ramp_end']=2.
    with pytest.raises(ValueError,match='平台'):
        CombinedRoute(d,cfg,core().flat_walking)
    d['config']['geometry']['step_height']=.05
    with pytest.raises(ValueError,match='范围'):
        CombinedCore(official_robot(),list(configuration()['joints']),settings(),d)


def test_anchor_alignment_is_smooth_and_translates_body_and_feet_together() -> None:
    c=core(); s=state(c); c.start(s,0.); c.initialize_gait(s,0.)
    c.gait.feet=c.world_feet(s); c.gait.feet[:,0]-=.05; c.path=s.position.copy(); c.path[0]-=.05
    before_feet=c.gait.feet.copy(); before_path=c.path.copy()
    c.align_support(s,.005)
    change=c.gait.feet-before_feet
    assert np.max(np.linalg.norm(change[:,:2],axis=1)) <= c.combined_tuning['route']['anchor_alignment_rate']*.005+1e-12
    assert change[:,:2] == pytest.approx(np.tile(c.path[:2]-before_path[:2],(4,1)))
    for _ in range(400):c.align_support(s,.005)
    assert c.alignment_remaining <= c.combined_tuning['route']['anchor_alignment_tolerance']
    assert c.gait.feet == pytest.approx(c.world_feet(s))


def test_stop_reference_only_advances_at_configured_rate() -> None:
    # 修复制动积分滞后不能造成参考跳变，也不能追随机身噪声把参考再向后移。
    c=core();s=state(c);c.start(s,0.);c.initialize_gait(s,0.)
    c.path[0]-=.02;before=c.path.copy();feet=c.gait.feet.copy()
    c.advance_stop_reference(s,.005)
    assert c.path[0]-before[0]==pytest.approx(c.combined_tuning['route']['entry_reference_rate']*.005)
    assert c.gait.feet==pytest.approx(feet)
    c.path[0]=s.position[0]+.02;before=c.path.copy();c.advance_stop_reference(s,.005)
    assert c.path==pytest.approx(before)


def test_new_start_restores_slope_profile_and_route_state() -> None:
    c=core(); s=state(c); c.start(s,0.); c.initialize_gait(s,0.)
    c.handoff('crawl',s,1.)
    assert c.walking is c.stairs_walking
    c.start(s,2.)
    assert c.walking is c.flat_walking and c.route.stage == 'ready' and c.gait is None
    assert c.handoffs == [] and c.activations == 2


def test_flat_envelope_brakes_before_slope_without_changing_phase() -> None:
    c = core(); r = c.route; r.stage = 'flat'
    p = np.array([r.ramp['x0']-r.cfg['slope_entry_lead']-.01, 0., .3])
    feet = np.tile(p, (4, 1))
    # 加速和制动复用同一限幅，坡面入口前剩余动能必须可在剩余平地内消除。
    limit, change = r.update(1., p, np.zeros(3), np.ones(4), feet, False, True)
    assert limit**2 <= r.cfg['slope_velocity']**2+2*c.flat_walking['acceleration']*.01+1e-10
    assert change is None and r.stage == 'flat'
    assert c.flat_walking['trot'] == c.slope_walking['trot']
    # 同一坡面节奏采用相同到速时间，最高速度仍由已验证的平地上限约束。
    assert c.flat_walking['acceleration']/c.flat_walking['maximum_velocity'] == pytest.approx(
        c.slope_walking['acceleration']/c.slope_walking['maximum_velocity'])


def test_platform_uses_own_speed_before_stair_handoff() -> None:
    c = core(); r = c.route; r.stage = 'platform'
    p = np.array([r.ramp['x1']+r.cfg['platform_entry_offset']+.01, 0., .9])
    # 平台限速独立配置，之后仍须经过四足稳定的交接制动阶段。
    limit, _ = r.update(1., p, np.zeros(3), np.ones(4), np.tile(p, (4, 1)), False, True)
    assert limit == r.cfg['platform_velocity']


def test_entry_crawl_limit_ends_when_body_reaches_first_step() -> None:
    c=core();r=c.route;r.stage='crawl';r.cfg['entry_crawl_velocity']=.02
    # 只对首阶前建立支撑的接近阶段限速，进入楼梯后恢复原楼梯速度。
    p=np.array([r.steps[0]['x0']-.1,0.,.9]);feet=np.tile(p,(4,1))
    limit,kind=r.update(1.,p,np.zeros(3),np.ones(4),feet,False,True)
    assert limit==.02 and kind is None
    p[0]=r.steps[0]['x0']+.01
    limit,kind=r.update(2.,p,np.zeros(3),np.ones(4),feet,False,True)
    assert limit==r.cfg['stairs_velocity'] and r.stage=='stairs'


def test_exit_requires_all_four_feet_beyond_last_riser() -> None:
    c = core(); r = c.route; r.stage = 'exit_brake'; r.entered = 0.
    p = np.array([r.steps[-1]['x1']+.35, 0., 1.1]); feet = np.tile(p, (4, 1))
    feet[0, 0] = r.steps[-1]['x1']+.02
    # 身体已过末阶不等于后足已清空棱边，必须四足全部处于最终平台后才切回高速。
    for t in (1., 2., 3.):
        assert r.update(t, p, np.zeros(3), np.ones(4), feet, True, True) == (0., None)
    feet[:, 0] = p[0]
    r.update(4., p, np.zeros(3), np.ones(4), feet, True, True)
    speed, kind = r.update(6., p, np.zeros(3), np.ones(4), feet, True, True)
    assert r.stage == 'finish' and kind == 'trot' and 0 < speed <= r.cfg['flat_velocity']
    distance = r.data['finish'][0]-r.cfg['goal_brake_distance']-p[0]
    assert speed**2/r.acceleration+speed*r.period <= distance+1e-10


def test_handoff_converts_com_reference_without_moving_body_or_feet() -> None:
    c = core(); s = state(c); c.start(s, 0.); c.initialize_gait(s, 0.)
    c.anchor = s.position.copy(); c.path = s.position.copy(); feet = c.gait.feet.copy()
    before = c.anchor[:2].copy(); target = c.target.copy()
    home = c.gait.home.copy()
    # 入阶由 base 转 COM，出阶再转回 base，参考空间的物理目标始终一致。
    c.handoff('crawl', s, 1.)
    offset = (s.rotation@c.mass_model.center(s.q))[:2]
    assert c.path[:2]+c.gait.shift-offset == pytest.approx(before)
    assert c.gait.feet == pytest.approx(feet)
    c.handoff('trot', s, 2.)
    assert not isinstance(c.gait, StairsGait) and c.gait.kind == 'trot'
    assert c.path[:2] == pytest.approx(before)
    assert c.gait.feet == pytest.approx(feet) and c.target == pytest.approx(target)
    assert c.gait.home == pytest.approx(home)


def test_rolling_exit_preserves_speed_only_on_cleared_platform() -> None:
    c = core()
    r = c.route
    x = r.steps[-1]['x1'] + .36
    pos = np.array([x, 0., 1.09])
    feet = pos + np.array([[.2,-.13,-.29], [.2,.13,-.29], [-.2,-.13,-.29], [-.2,.13,-.29]])
    velocity = np.array([.04, 0., 0.])
    r.change('stairs', 0., pos)
    # 摆腿仍在进行时，路线保持楼梯控制的制动请求。
    assert r.update(.1, pos, velocity, np.ones(4), feet, False, True) == (0., None)
    assert r.stage == 'exit_brake'
    for actual, contacts, speed in ((feet, [1.,1.,1.,0.], .04),
                                     (feet, [1.,1.,1.,1.], .2)):
        vel = np.array([speed, 0., 0.])
        assert r.update(.2, pos, vel, np.asarray(contacts), actual, False, True,
                        rolling_exit_speed=.04) == (0., None)
    unsafe = feet.copy()
    unsafe[-1, 0] = r.steps[-1]['x1']
    assert r.update(.3, pos, velocity, np.ones(4), unsafe, False, True,
                    rolling_exit_speed=.04) == (0., None)
    limit, kind = r.update(.4, pos, velocity, np.ones(4), feet, False, True, rolling_exit_speed=.04)
    assert kind == 'trot' and r.stage == 'finish' and limit > .04


def test_rolling_exit_waits_for_landing_and_starts_from_current_reference() -> None:
    c = core()
    s = state(c, c.route.steps[-1]['x1']+.42)
    c.start(s, 0.)
    c.initialize_gait(s, 0.)
    c.handoff('crawl', s, 1.)
    c.speed = .03
    c.gait.feet = c.world_feet(s)
    # 尚未完成末腿承重交接时，即使给出楼梯速度也不能切换。
    assert c.rolling_exit_speed(s) is None
    c.gait.landing_stable = c.gait.planning['landing_blend_seconds']
    assert c.rolling_exit_speed(s) == pytest.approx(.03)
    feet, reference = c.gait.feet.copy(), c.anchor.copy()
    c.handoff('trot', s, 2., rolling=True)
    assert c.gait.kind == 'trot' and c.speed == pytest.approx(.03)
    assert c.gait.feet == pytest.approx(feet)
    assert c.path[:2] == pytest.approx(reference[:2])
