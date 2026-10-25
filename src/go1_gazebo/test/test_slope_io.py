"""斜坡节点遥测与验收结果边界；不启动 DDS。"""
import json

import numpy as np

from go1_gazebo.slope_node import SlopeNode
from go1_gazebo.slope_check import SlopeCheck
from go1_gazebo.standing_core import Feedback
from test_slope import core


def test_slope_telemetry_extends_existing_protocol() -> None:
    node = object.__new__(SlopeNode)
    node.core = core()
    node.contact_messages = {}
    node.cfg = {'legs': ['FR', 'FL', 'RR', 'RL']}
    state = Feedback(node.core.nominal.copy(), np.zeros(12), np.array([0., 0., .32]),
        np.zeros(3), np.eye(3), np.zeros(3), np.ones(4))
    values = node.telemetry_fields(state)
    assert values['terrain_scene'] == 'slope' and len(values['support_force_reference']) == 4
    assert len(values['target_velocity']) == 12
    assert values['motion_state'] == 'rising' and values['ground_height'] == 0.
    assert json.loads(json.dumps(values, allow_nan=False))['pitch_reference'] == 0.


def test_acceptance_cannot_pass_without_crossing_or_support_samples() -> None:
    node = object.__new__(SlopeCheck)
    control = core()
    node.data, node.slope_tuning = control.terrain, control.slope_tuning
    node.rows = [dict(phase='slope_travel', position=[.5, 0, .3]),
                 dict(phase='slope_travel', position=[1.2, 0, .3])]
    # 补齐现有验收协议的参考速度误差字段；仍验证未跨坡和缺少支撑样本必定失败。
    values = dict(maximum_tilt=0., maximum_roll=0., maximum_pitch_error=0.,
        minimum_clearance=.29, maximum_height_error=0., lateral_error=0., speed_rmse=0., tracking_speed_rmse=0.,
        swing_clearance=[.04]*4, slip=dict(windows=0, maximum=0., p95=0., slip_fraction=0.))
    checks = node.assess(values)
    assert not checks['terrain_crossed'] and not checks['stance_slip']
    assert all(type(value) is bool for value in checks.values())
