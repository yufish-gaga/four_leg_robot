"""连续前摆的棱边净空、端点和无可行下降区间边界。"""
import numpy as np
import pytest

from go1_gazebo.gait import smooth
from go1_gazebo.stairs_geometry import clearance_timing, inverse_smooth, swing_point
from test_stairs import core


@pytest.mark.parametrize('value', [0., .2, .5, .8, 1.])
def test_inverse_quintic_preserves_exact_endpoints(value: float) -> None:
    # 数值反解端点必须精确，不能把零长度下降区间误当成极短可行区间。
    phase = inverse_smooth(value)
    assert smooth(phase) == pytest.approx(value, abs=1e-8)
    if value in (0., 1.):
        assert phase == value


@pytest.mark.parametrize('start_x,end_x', [(.93, 1.07), (.95, 1.10), (.96, 1.08)])
def test_curve_keeps_original_peak_over_riser_and_moves_at_apex(start_x: float, end_x: float) -> None:
    c = core()
    cfg = c.stairs_tuning['planning']
    start, end = np.array([start_x, -.15, .02]), np.array([end_x, -.15, .048])
    timing = clearance_timing(c.terrain, start, end, cfg)
    points = np.array([swing_point(start, end, p, .095, cfg, timing) for p in np.linspace(0., 1., 2001)])
    # 足球及跟踪余量覆盖立面时保持原峰高，不能用更低抬脚换取流畅。
    padding = c.terrain['config']['robot']['foot_radius']+cfg['foothold_tracking_margin']
    assert points[np.abs(points[:, 0]-1.) < padding, 2] == pytest.approx(.095)
    assert points[0] == pytest.approx(start) and points[-1] == pytest.approx(end)
    assert np.all(np.diff(points[:, 0]) >= -1e-12)
    assert swing_point(start, end, .501, .095, cfg, timing)[0] > swing_point(start, end, .499, .095, cfg, timing)[0]
    # 所有允许触地的相位均已结束水平推进，避免落脚时仍有切向参考速度。
    for phase in np.linspace(cfg['touchdown_fraction'], 1., 11):
        assert swing_point(start, end, phase, .095, cfg, timing)[:2] == pytest.approx(end[:2])


def test_riser_requires_space_to_descend_after_foot_sphere_clears() -> None:
    c = core()
    # 目标尚未越过立面加足球半径时，禁止生成几乎瞬时下降的轨迹。
    with pytest.raises(ValueError, match='no_safe_swing'):
        clearance_timing(c.terrain, np.array([.93, -.15, .02]),
                         np.array([1.01, -.15, .048]), c.stairs_tuning['planning'])
