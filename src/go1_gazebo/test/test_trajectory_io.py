"""验证足端计划写入 ROS 消息时的关节完整性、保持姿态与时间精度。"""
from types import SimpleNamespace

import numpy as np

from go1_gazebo.model import configuration
from go1_gazebo.trajectory_check import goal_message, prepare, settings


def test_full_joint_goal_and_nanosecond_times() -> None:
    cfg = configuration()
    motion = settings()
    model, curve, plan = prepare(cfg, motion)['FR']
    # 纯消息构建无需启动 ROS 节点，验证动作发出前即可发现的格式安全问题。
    goal = goal_message(SimpleNamespace(cfg=cfg), model, plan, 123.456789123)
    names = list(cfg['joints'])
    assert goal.trajectory.joint_names == names
    assert goal.trajectory.header.stamp.sec == 123
    assert goal.trajectory.header.stamp.nanosec == 456789123
    stamps = [p.time_from_start.sec*10**9+p.time_from_start.nanosec for p in goal.trajectory.points]
    assert stamps[0] == 0 and stamps[-1] == round(curve.duration*1e9)
    assert np.all(np.diff(stamps) > 0)
    for point in goal.trajectory.points:
        assert len(point.positions) == len(point.velocities) == len(point.accelerations) == 12
        for name in names:
            if name not in model.names:
                index = names.index(name)
                assert point.positions[index] == cfg['joints'][name]['initial']
                assert point.velocities[index] == point.accelerations[index] == 0
    assert all(t.position == cfg['test']['joint_tolerance'] for t in goal.goal_tolerance)
