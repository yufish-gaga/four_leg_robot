"""连续支撑预览的几何可行性与缺接触安全门控独立验证。"""
import numpy as np
import pytest

from go1_gazebo.stairs_geometry import support_target
from go1_gazebo.support_reference import support_preview
from test_landing_handoff import fixture


def test_preview_connects_targets_inside_full_support_polygon() -> None:
    feet = np.array([[.2,-.1,0.],[.2,.1,0.],[-.2,-.1,0.],[-.2,.1,0.]])
    p = dict(landing_stable_seconds=.08,landing_blend_seconds=.12,
             target_margin=.024,maximum_lateral_shift=.095)
    targets, fractions = [], []
    for elapsed in np.linspace(.08,.12,101):
        target, fraction = support_preview(np.zeros(3),feet,np.eye(3),(0,3),(.0072,.03024),elapsed,p)
        assert support_target(target,feet[:,:2],.018) == pytest.approx(target)
        targets.append(target);fractions.append(fraction)
    assert fractions[0] == 0. and fractions[-1] == pytest.approx(1.)
    assert np.all(np.diff(fractions)>=0.)
    # 端点五次连接的首个增量远小于中段增量，不引入目标位置跳变。
    increments=np.linalg.norm(np.diff(targets,axis=0),axis=1)
    assert max(increments[0],increments[-1]) < .002*max(increments)


def test_missing_support_overrides_preview_without_authorizing_lift() -> None:
    c,state,actual = fixture()
    g,p = c.gait,c.stairs_tuning['planning']
    p['continuous_support_preview']=p['contact_aware_reference']=True
    # fixture 使用独立楼梯的 0.20 s 交接时间，须等实际配置的交接完成。
    for i in range(50):g.update(1.+i*.005,.005,.048,.048,state.position,0.,actual)
    assert g.support_preview_fraction == pytest.approx(1.)
    previous=g.landing_blend_elapsed
    g.contacts[3]=0.
    g.update(1.25,.005,.048,.048,state.position,0.,actual)
    assert g.recovering_support and g.landing_stable == 0.
    assert g.landing_blend_elapsed == pytest.approx(previous)
    assert g.stage == 'settle' and g.lift_count == 0 and g.leg == 1
