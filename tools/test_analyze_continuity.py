"""连续性统计必须使用实际反馈，并对坏时间戳明确失败。"""
import copy

import pytest

from analyze_continuity import metrics


def test_uniform_motion_has_zero_ripple_and_acceleration() -> None:
    # 合成匀速样本用于校验统计口径，不能替代真实仿真。
    rows = [dict(time=i*.02, position=[i*.0004, 0., .3], velocity=[.02, 0., 0.],
                 body_reference=[i*.0004, 0., .3], stage='swing') for i in range(101)]
    m = metrics(rows)
    assert m['mean_progress_speed'] == pytest.approx(.02)
    assert m['longitudinal_speed_std'] < 1e-12
    assert m['reference_acceleration_p99'] < 1e-10
    assert m['near_zero_fraction'] == 0. and m['reverse_fraction'] == 0.
    assert m['stage_fractions']['swing'] == pytest.approx(1.)
    broken = copy.deepcopy(rows)
    broken[20]['time'] = broken[19]['time']
    with pytest.raises(ValueError, match='严格递增'):
        metrics(broken)
    with pytest.raises(ValueError, match='记录时长不足'):
        metrics(rows[:2])
