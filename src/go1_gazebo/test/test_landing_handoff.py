"""旧足瞬时缺接触不得令已完成的 IK 和支撑预览回跳；起脚确认仍连续计时。"""
import copy

import numpy as np
import pytest

from go1_gazebo.stairs_core import StairsCore
from go1_gazebo.standing_core import Feedback
from test_stairs import gait_fixture


def fixture() -> tuple[StairsCore, Feedback, np.ndarray]:
    c, state = gait_fixture()
    g, p = c.gait, c.stairs_tuning['planning']
    p['continuous_landing_handoff'] = True
    # 仅为单元复现延长四足阶段，真实候选的 0.16 s 最短停留没有改变。
    g.cfg = copy.deepcopy(g.cfg)
    g.cfg['crawl']['step_seconds'] = g.cfg['crawl']['transfer_seconds']+g.cfg['crawl']['swing_seconds']+1.
    g.stage, g.state, g.leg = 'settle', 'walking', 1
    return c, state, c.world_feet(state)


def test_partial_ik_handoff_pauses_instead_of_resetting_on_old_foot_loss() -> None:
    c, state, actual = fixture()
    g = c.gait
    for i in range(10):g.update(1.+i*.005,.005,.048,.048,state.position,0.,actual)
    progress, weight = g.landing_blend_elapsed, c.landing_feedback_weight()
    g.contacts[3] = 0.
    g.update(1.05,.005,.048,.048,state.position,0.,actual)
    assert g.landing_stable == 0. and g.touchdown_stable > 0.
    assert g.landing_blend_elapsed == pytest.approx(progress)
    assert c.landing_feedback_weight() == pytest.approx(weight)
    assert g.leg == 1 and g.lift_count == 0


def test_completed_ik_handoff_holds_while_support_preview_reconfirms() -> None:
    c, state, actual = fixture()
    g, p = c.gait, c.stairs_tuning['planning']
    for i in range(50):g.update(1.+i*.005,.005,.048,.048,state.position,0.,actual)
    assert c.landing_feedback_weight() == 0.
    distance = g.preview_distance
    g.contacts[3] = 0.
    g.update(1.25,.005,.048,.048,state.position,0.,actual)
    assert g.landing_stable == 0. and c.landing_feedback_weight() == 0.
    # 只保持 IK 参考；重心预览须服从实际接触，不能跨缺失支撑继续追旧计划。
    assert g.preview_distance == pytest.approx(.048*p['balance_horizon'])
    assert g.stage == 'settle' and g.leg == 1 and g.lift_count == 0
