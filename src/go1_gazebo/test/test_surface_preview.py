"""连续预览在起脚首帧不得突跳机身高度，摆腿末端必须回到同一地形参考。"""
import numpy as np
import pytest

from test_stairs import gait_fixture


def test_continuous_surface_does_not_raise_body_at_lift() -> None:
    c, _ = gait_fixture()
    g = c.gait
    c.stairs_tuning['planning']['continuous_surface_preview'] = True
    g.active[0] = True
    g.starts[:] = g.feet
    g.ends[:] = g.feet
    g.ends[0, 2] += .03
    base = c.walking['height']+np.mean(g.feet[:, 2]-c.walking['contact_height'])
    c.height_reference = base
    g.elapsed = 0.
    c.surface_reference(.005)
    assert c.height_reference == pytest.approx(base)
    g.elapsed = c.walking['crawl']['swing_seconds']
    c.surface_reference(1.)
    assert c.height_reference == pytest.approx(base+.03/4)
