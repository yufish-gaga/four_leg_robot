"""无需启动 DDS 的节点边界测试：关节重排、缺项拒绝、复位门槛和停用输出。"""
from types import SimpleNamespace
from unittest.mock import Mock

import numpy as np
import pytest

from nav_msgs.msg import Odometry
from ros_gz_interfaces.msg import Contact, Contacts
from sensor_msgs.msg import Imu, JointState
from std_srvs.srv import Trigger

from go1_gazebo.model import configuration, official_robot
from go1_gazebo.standing_core import Feedback, StandingCore, settings
from go1_gazebo.standing_node import StandingNode, contact_present


def test_silent_contact_expires_and_self_collision_is_not_ground() -> None:
    cfg = configuration()
    message = Contacts(contacts=[Contact()])
    message.header.stamp.sec = 2
    message.contacts[0].collision2.name = 'ground_plane::ground::collision'
    assert contact_present(message, 2.01, cfg)
    assert not contact_present(message, 2.04, cfg)
    message.contacts[0].collision2.name = 'go1::FR_calf::collision'
    assert not contact_present(message, 2.01, cfg)


def test_feedback_joint_mapping_and_missing_values() -> None:
    cfg = configuration()
    names = list(cfg['joints'])
    joint = JointState(name=names[::-1], position=list(np.arange(12., dtype=float)),
                       velocity=[0.0]*12, effort=[0.0]*12)
    imu, odom = Imu(), Odometry()
    imu.orientation.w = odom.pose.pose.orientation.w = 1.0
    contacts = {leg: Contacts(contacts=[Contact()]) for leg in cfg['legs']}
    for message in (joint, imu, odom, *contacts.values()):
        message.header.stamp.sec = 2
    # 缓存消息来自不同话题，统一关节映射并按最旧时间戳检查新鲜度。
    node = SimpleNamespace(cfg=cfg, names=names, joints=joint, imu=imu, odom=odom,
        contact_messages=contacts, get_clock=lambda: SimpleNamespace(
            now=lambda: SimpleNamespace(nanoseconds=2010000000)))
    feedback, age = StandingNode.feedback(node)
    assert np.array_equal(feedback.q, np.arange(12.)[::-1])
    assert age == pytest.approx(.01)
    # 足端离地后不发空消息，旧接触事件不得污染连续反馈的新鲜度。
    for message in contacts.values():
        message.header.stamp.sec = 1
    airborne, age = StandingNode.feedback(node)
    assert age == pytest.approx(.01) and not np.any(airborne.contacts)
    joint.position.pop()
    with pytest.raises(ValueError, match='映射不完整'):
        StandingNode.feedback(node)


@pytest.mark.parametrize('fault', ['stale', 'inactive', 'tilted', 'none'])
def test_reset_service_safety_gate(fault: str) -> None:
    core = StandingCore(official_robot(), list(configuration()['joints']), settings())
    core.protect('requested')
    state = Feedback(core.nominal.copy(), np.zeros(12), np.array([0., 0., .32]),
                     np.zeros(3), np.eye(3), np.zeros(3), np.ones(4))
    if fault == 'tilted':
        state.rotation = np.diag([1., -1., -1.])
    node = SimpleNamespace(core=core, tuning=core.cfg, enabled=fault != 'inactive',
        feedback=lambda: (state, 1. if fault == 'stale' else 0.),
        get_clock=lambda: SimpleNamespace(now=lambda: SimpleNamespace(nanoseconds=2000000000)),
        get_logger=lambda: Mock())
    response = StandingNode.on_reset(node, Trigger.Request(), Trigger.Response())
    assert response.success == (fault == 'none')
    assert core.mode == ('rising' if fault == 'none' else 'protected')


def test_deactivation_sends_protection_and_stops_heartbeat() -> None:
    core = StandingCore(official_robot(), list(configuration()['joints']), settings())
    node = SimpleNamespace(enabled=True, auto_activate=True, core=core, command=Mock())
    StandingNode.on_deactivate(node, None)
    assert not node.enabled and not node.auto_activate
    assert core.mode == 'protected' and core.reason == 'lifecycle_deactivated'
    # ROS 序列为 array('d')，按数值比较而不是要求 Python list 表示。
    assert list(node.command.publish.call_args.args[0].data) == [0.0]*25
