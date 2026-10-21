"""重心换向连续性、四足确认及停步回归。"""
import numpy as np
import pytest

from test_stairs import gait_fixture


def test_lift_first_frame_outputs_measured_start_instead_of_stale_stance() -> None:
    c, state = gait_fixture()
    g = c.gait
    actual = c.world_feet(state)
    # 对应 GUI 中起脚换基准的故障：支撑跟踪误差不得带到摆腿首帧。
    g.feet[g.leg, 0] -= .014
    g.begin_swing(1., .032, actual)
    assert g.feet[g.leg] == pytest.approx(actual[g.leg])
    assert g.starts[g.leg] == pytest.approx(actual[g.leg])


def test_support_confirmation_overlaps_transfer_without_shortening_minimum() -> None:
    c, state = gait_fixture()
    g, p = c.gait, c.stairs_tuning['planning']
    actual = c.world_feet(state)
    g.com[:2] = np.mean(np.delete(actual[:, :2], g.leg, axis=0), axis=0)
    g.margin, g.velocity[:] = .04, 0.
    # 转移尚未结束时可累计确认，但即使条件已满足也不能提前起脚。
    g.elapsed = c.walking['crawl']['transfer_seconds']-2*p['support_stable_seconds']
    g.transfer(1., p['support_stable_seconds'], .028, True, actual)
    assert g.support_stable == pytest.approx(p['support_stable_seconds'])
    assert not np.any(g.active) and not g.blocked
    g.transfer(1.05, p['support_stable_seconds']+.0001, .028, True, actual)
    assert g.active[g.leg]


def test_support_loss_during_transfer_clears_parallel_confirmation() -> None:
    c, state = gait_fixture()
    g, p = c.gait, c.stairs_tuning['planning']
    actual = c.world_feet(state)
    g.com[:2] = np.mean(np.delete(actual[:, :2], g.leg, axis=0), axis=0)
    g.margin, g.velocity[:] = .04, 0.
    g.support_stable = p['support_stable_seconds']
    # 固定转移阶段内丢失支撑同样清零，恢复后必须重新累计完整稳定窗口。
    g.contacts[(g.leg+1) % 4] = 0.
    g.transfer(1., .005, .028, True, actual)
    assert g.support_stable == 0. and not np.any(g.active)
    g.contacts[:] = 1.
    g.elapsed = c.walking['crawl']['transfer_seconds']
    g.transfer(1.005, .005, .028, True, actual)
    assert g.blocked and not np.any(g.active)


@pytest.mark.parametrize('dt', [.005, .01, .02])
def test_shift_limits_acceleration_through_leg_reversal_and_stop(dt: float) -> None:
    # 直接切换支撑三角形后，速度变化仍必须受加速度限制。
    c, state = gait_fixture()
    g, p = c.gait, c.stairs_tuning['planning']
    actual = c.world_feet(state)
    for leg, moving in [(0, True), (3, True), (1, True), (2, True), (2, False)]:
        g.leg = leg
        for _ in range(round(2./dt)):
            previous, velocity = g.shift.copy(), g.shift_velocity.copy()
            g.body_shift(dt, moving, actual)
            assert np.max(np.abs(g.shift_velocity-velocity)) <= p['shift_acceleration']*dt+1e-12
            assert np.max(np.abs(g.shift_velocity)) <= p['shift_rate']+1e-12
            assert g.shift-previous == pytest.approx(g.shift_velocity*dt)
    assert np.linalg.norm(g.shift) < .0001
    assert np.linalg.norm(g.shift_velocity) < .0001


def test_preview_requires_continuous_four_foot_contact_and_never_lifts() -> None:
    c, state = gait_fixture()
    g, p = c.gait, c.stairs_tuning['planning']
    actual = c.world_feet(state)
    g.stage, g.state = 'settle', 'walking'
    g.landing_stable = p['landing_stable_seconds']-.01
    g.contacts[0] = 0.
    g.update(1., .005, .018, .018, state.position, 0., actual)
    assert g.landing_stable == 0. and g.lift_count == 0
    g.contacts[:] = 1.
    # 当前腿的支撑目标在左侧，下一腿在右侧；四足确认后才提前换向。
    from go1_gazebo.stairs_geometry import continuous_support_target
    g.shift = continuous_support_target(g.path[:2], np.delete(actual[:, :2], g.leg, axis=0),
        g.heading, g.preview_distance, p['target_margin'])-g.path[:2]
    before = g.shift.copy()
    g.shift_velocity[:] = 0.
    g.body_shift(.005, True, actual)
    assert g.shift == pytest.approx(before)
    # 仅达到接触稳定门槛时，新足尚未完成承重渐变，仍保持当前支撑区。
    g.landing_stable = p['landing_stable_seconds']
    g.body_shift(.005, True, actual)
    assert g.shift == pytest.approx(before)
    g.landing_stable = max(p['landing_stable_seconds'], p['landing_blend_seconds'])
    g.body_shift(.005, True, actual)
    assert g.shift[1] < before[1] and g.lift_count == 0


def test_unstable_landing_cannot_start_the_next_leg() -> None:
    c, state = gait_fixture()
    g = c.gait
    actual = c.world_feet(state)
    g.stage, g.state = 'settle', 'walking'
    g.elapsed = c.walking['crawl']['step_seconds']
    g.contacts[g.leg] = 0.
    with pytest.raises(ValueError, match='unstable_touchdown'):
        g.update(3., .005, .018, .018, state.position, 0., actual)
    assert not np.any(g.active) and g.order_index == 0


@pytest.mark.parametrize('offset', [.003, -.001])
def test_settling_reference_descends_without_raising_or_shifting_foot(offset: float) -> None:
    c, state = gait_fixture()
    g = c.gait
    actual = c.world_feet(state)
    g.stage, g.state = 'settle', 'walking'
    g.feet[:] = actual
    g.ends[:] = actual
    g.feet[g.leg, 2] += offset
    before = g.feet.copy()
    # 高位触地参考限速向踏面收敛，低于规划高度的已承重足不被向上拉。
    g.update(1., .005, .025, .025, state.position, 0., actual)
    expected = min(max(offset, 0.), g.planning['settling_descent_rate']*.005)
    assert g.feet[g.leg, 2] == pytest.approx(before[g.leg, 2]-expected)
    assert g.feet[:, :2] == pytest.approx(before[:, :2])
    assert g.lift_count == 0


def test_landed_leg_does_not_preview_another_full_swing() -> None:
    c, state = gait_fixture()
    g = c.gait
    g.stage, g.state = 'settle', 'walking'
    # 尚未开始下一腿预转移时，只保留当前落脚的短时平衡预测。
    g.update(1., .005, .025, .025, state.position, 0., c.world_feet(state))
    assert g.preview_distance == pytest.approx(.025*g.planning['balance_horizon'])


def test_next_support_preview_matches_transfer_and_resets_on_contact_loss() -> None:
    c, state = gait_fixture()
    g, p = c.gait, c.stairs_tuning['planning']
    g.stage, g.state = 'settle', 'walking'
    g.landing_stable = max(p['landing_stable_seconds'], p['landing_blend_seconds'])-.005
    # 连续接触达到下一腿预转移门槛的同一帧，就使用完整摆腿预测。
    g.update(1., .005, .028, .028, state.position, 0., c.world_feet(state))
    expected = .028*(g.cfg['crawl']['swing_seconds']+p['balance_horizon'])
    assert g.preview_distance == pytest.approx(expected)
    assert g.lift_count == 0
    g.contacts[(g.leg+1) % 4] = 0.
    g.update(1.005, .005, .028, .028, state.position, 0., c.world_feet(state))
    assert g.preview_distance == pytest.approx(.028*p['balance_horizon'])
    assert g.landing_stable == 0. and g.lift_count == 0


@pytest.mark.parametrize('angle', [0., .7, -1.2])
def test_support_corridor_covers_swing_and_preserves_forward_position(angle: float) -> None:
    from go1_gazebo.gait import triangle_margin
    from go1_gazebo.stairs_geometry import continuous_support_target
    # 旋转后的纵向坐标不应被支撑目标拉向后方，整段预测仍需保留余量。
    heading = np.array([[np.cos(angle), -np.sin(angle), 0.],
                        [np.sin(angle), np.cos(angle), 0.], [0., 0., 1.]])
    triangle = np.array([[.2, .15], [-.2, .15], [-.2, -.15]])@heading[:2, :2].T
    origin = np.array([1., 2.])
    target = continuous_support_target(origin, triangle+origin, heading, .02, .035)
    assert (heading[:2, :2].T@(target-origin))[0] == pytest.approx(0., abs=1e-12)
    for distance in np.linspace(0., .02, 21):
        assert triangle_margin(target+distance*heading[:2, 0], triangle+origin) >= .035-1e-12


def test_reachable_tread_is_not_discarded_when_ideal_foothold_is_too_far() -> None:
    from go1_gazebo.stairs_geometry import safe_landing
    c, _ = gait_fixture()
    # 对应 Gazebo 0.025 m/s 探索中的失败区间，安全踏面与最大步长仍有交集。
    start, ideal = np.array([.944, -.15, .02]), np.array([1.20, -.15, .03])
    target = safe_landing(c.terrain, start, ideal, .22, .01)
    assert target == pytest.approx([1.164, -.15, .03])
    assert target[0]-start[0] <= .22+1e-12


def test_swing_ik_uses_measured_body_without_releasing_stance_reference() -> None:
    c, state = gait_fixture()
    state.position[:2] = [.02, -.01]
    feet = c.world_feet(state)
    c.gait.active[0] = True
    # 摆腿已在正确世界落点时不应追随机身参考误差，三条支撑腿仍生成机身校正。
    c.set_targets(feet, np.array([0., 0., state.position[2]]), state.rotation, .1, state)
    assert c.target[:3] == pytest.approx(state.q[:3], abs=1e-6)
    assert np.linalg.norm(c.target[3:]-state.q[3:]) > .001


def test_landing_ik_blends_continuously_between_body_frames() -> None:
    c, state = gait_fixture()
    state.position[:2] = [.02, -.01]
    feet = c.world_feet(state)
    results = []
    # 中点必须连接相同种子下两套逆解，避免把姿态矩阵线性混合后当成旋转。
    for weight in (0., 1., .5):
        c.target = state.q.copy()
        weights = np.zeros(4); weights[0] = weight
        c.set_targets(feet, np.array([0., 0., state.position[2]]), state.rotation, .1, state, weights)
        results.append(c.target.copy())
    assert results[2][:3] == pytest.approx((results[0][:3]+results[1][:3])/2)
    assert results[2][3:] == pytest.approx(results[0][3:])


def test_large_lateral_demand_falls_back_without_losing_support_margin() -> None:
    from go1_gazebo.gait import triangle_margin
    from go1_gazebo.stairs_geometry import continuous_support_target
    # 路线余量不足时允许少量纵向调整，不能继续把机身推向踏面侧边。
    triangle = np.array([[.2, .15], [-.2, .15], [-.2, -.15]])
    origin = np.array([.07, 0.])
    target = continuous_support_target(origin, triangle, np.eye(3), .02, .025, .075)
    assert abs(target[1]) <= .075+1e-12
    assert triangle_margin(target, triangle) >= .025-1e-12
    assert target[0] < origin[0]
