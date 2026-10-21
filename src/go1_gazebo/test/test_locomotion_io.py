"""速度与步态服务的输入边界，不创建 ROS 图或仿真实例。"""
from types import SimpleNamespace
from unittest.mock import Mock
import json

import numpy as np
from geometry_msgs.msg import Twist
from std_srvs.srv import SetBool

from go1_gazebo.locomotion_core import LocomotionCore
from go1_gazebo.locomotion_node import LocomotionNode
from go1_gazebo.locomotion_check import LocomotionCheck
from go1_gazebo.model import configuration, official_robot
from go1_gazebo.standing_core import settings
from test_gait import walking


def test_unsupported_twist_requests_stop() -> None:
    core = LocomotionCore(official_robot(), list(configuration()['joints']), settings(), walking())
    core.receive([.05, 0., 0., 0., 0., 0.], 1.)
    node = SimpleNamespace(core=core, get_clock=lambda: SimpleNamespace(
        now=lambda: SimpleNamespace(nanoseconds=2000000000)), get_logger=lambda: Mock())
    message = Twist()
    message.linear.y = .1
    LocomotionNode.on_velocity(node, message)
    assert core.commanded == 0. and core.command_stamp == 2.


def test_selection_requires_measured_body_to_stop() -> None:
    # 服务响应字段必须是真实字符串，不能用未配置的 Mock 代替。
    gait = Mock(kind='trot')
    core = SimpleNamespace(mode='standing', gait=gait, walking={'gait_switch_speed': .025},
                           feedback_state=SimpleNamespace(velocity=np.array([.1, 0., 0.])))
    node = SimpleNamespace(core=core, get_logger=lambda: Mock())
    result = LocomotionNode.select_gait(node, SetBool.Request(data=True), SetBool.Response())
    assert not result.success and not gait.switch.called
    core.feedback_state.velocity[:] = 0.
    result = LocomotionNode.select_gait(node, SetBool.Request(data=True), SetBool.Response())
    assert result.success
    gait.switch.assert_called_once_with(True)


def test_acceptance_checks_are_json_serializable() -> None:
    # 覆盖整套判定的输出边界，避免真实运行结束后才因 NumPy 布尔值丢失 JSON。
    cfg = walking()
    node = SimpleNamespace(walking=cfg, tuning=settings(),
        rows=[dict(time=0., effort=[0.]*12), dict(time=.025, effort=[0.]*12)],
        valid_walk=lambda *args: True, stopped=lambda values: True)
    result = dict(crawl={}, trot={'distance': 5., 'diagonal_fraction': .4},
                  crawl_stop={}, trot_stop={}, timeout_stop={}, restart_distance=.08)
    checks = LocomotionCheck.assess(node, result)
    assert all(type(value) is bool for value in checks.values())
    assert all(json.loads(json.dumps(checks)).values())
