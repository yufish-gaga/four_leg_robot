"""按顺序执行四条单腿足端轨迹，并用 Gazebo 真值验收；仅允许悬挂场景。"""
import argparse
import json
from pathlib import Path
from typing import Any

from ament_index_python.packages import get_package_share_directory
from action_msgs.msg import GoalStatus
from control_msgs.action import FollowJointTrajectory
from control_msgs.msg import JointTolerance
import numpy as np
import yaml

import rclpy
from rclpy.action import ActionClient
from rclpy.task import Future
from rclpy.utilities import remove_ros_args
from trajectory_msgs.msg import JointTrajectoryPoint

from go1_gazebo.foot_trajectory import FootTrajectory, JointPlan, plan_leg
from go1_gazebo.kinematics import LegKinematics
from go1_gazebo.model import configuration, official_robot, validate_targets
from go1_gazebo.trajectory_probe import TrajectoryProbe, analyse


def settings() -> dict[str, Any]:
    path = Path(get_package_share_directory('go1_gazebo')) / 'config/foot_trajectory.yaml'
    return yaml.safe_load(path.read_text())


def prepare(cfg: dict[str, Any], motion: dict[str, Any]) -> dict[str, tuple]:
    # 全部腿先离线预检，任何一个不可达或越界目标都在发送任何动作前拒绝。
    robot = official_robot()
    prepared = {}
    baseline = {name: setting['initial'] for name, setting in cfg['joints'].items()}
    for leg in cfg['legs']:
        model = LegKinematics.from_urdf(robot, leg)
        initial = np.array([baseline[name] for name in model.names])
        curve = FootTrajectory.for_leg(model, initial, motion)
        plan = plan_leg(model, curve, initial, motion)
        for values in plan.positions:
            validate_targets({**baseline, **dict(zip(model.names, values))}, cfg)
        prepared[leg] = (model, curve, plan)
    return prepared


def goal_message(probe: TrajectoryProbe, model: LegKinematics, plan: JointPlan,
                 start: float) -> FollowJointTrajectory.Goal:
    goal = FollowJointTrajectory.Goal()
    names = list(probe.cfg['joints'])
    goal.trajectory.joint_names = names
    goal.trajectory.header.stamp.sec, goal.trajectory.header.stamp.nanosec = divmod(round(start*1e9), 10**9)
    initial = {name: setting['initial'] for name, setting in probe.cfg['joints'].items()}
    for time, angles, speeds, accels in zip(plan.times, plan.positions, plan.velocities, plan.accelerations):
        positions = {**initial, **dict(zip(model.names, angles))}
        velocity = dict(zip(model.names, speeds))
        acceleration = dict(zip(model.names, accels))
        point = JointTrajectoryPoint(positions=[float(positions[name]) for name in names],
                                     velocities=[float(velocity.get(name, 0)) for name in names],
                                     accelerations=[float(acceleration.get(name, 0)) for name in names])
        point.time_from_start.sec, point.time_from_start.nanosec = divmod(round(float(time)*1e9), 10**9)
        goal.trajectory.points.append(point)
    goal.goal_tolerance = [JointTolerance(name=name, position=probe.cfg['test']['joint_tolerance']) for name in names]
    return goal


def wait(probe: TrajectoryProbe, future: Future, timeout: float) -> Any:
    rclpy.spin_until_future_complete(probe, future, timeout_sec=timeout)
    if not future.done():
        raise TimeoutError('等待轨迹动作超时')
    if future.exception() is not None:
        raise future.exception()
    return future.result()


def execute(probe: TrajectoryProbe, client: ActionClient, goal: FollowJointTrajectory.Goal,
            timeout: float) -> None:
    handle = wait(probe, client.send_goal_async(goal), timeout)
    if not handle.accepted:
        raise ValueError('控制器拒绝轨迹目标')
    try:
        response = wait(probe, handle.get_result_async(), timeout)
        if response.status != GoalStatus.STATUS_SUCCEEDED or response.result.error_code != FollowJointTrajectory.Result.SUCCESSFUL:
            raise ValueError(f'轨迹动作失败：{response.status} {response.result.error_string}')
    except Exception:
        # 异常或超时后显式取消动作，避免验收进程退出后还继续运动。
        wait(probe, handle.cancel_goal_async(), timeout)
        raise


def run(probe: TrajectoryProbe, prepared: dict[str, tuple], motion: dict[str, Any],
        output: Path, legs: list[str]) -> dict[str, Any]:
    probe.require_fixture(True)
    probe.wait_ready()
    client = ActionClient(probe, FollowJointTrajectory, 'joint_trajectory_controller/follow_joint_trajectory')
    if not client.wait_for_server(timeout_sec=motion['server_timeout']):
        raise TimeoutError('轨迹动作服务器未就绪')
    probe.spin_for(motion['start_delay'])
    homes = {leg: model.origin+curve.waypoints[0] for leg, (model, curve, plan) in prepared.items()}
    results = {}
    for leg in legs:
        model, curve, plan = prepared[leg]
        if probe.sim_time is None:
            raise TimeoutError('仿真时钟未就绪')
        start = probe.sim_time + motion['start_delay']
        probe.begin()
        goal = goal_message(probe, model, plan, start)
        execute(probe, client, goal, curve.duration+motion['start_delay']+motion['completion_timeout'])
        probe.spin_for(motion['start_delay'])
        probe.recording = False
        results[leg] = analyse(probe, model, curve, plan, start, motion, homes, output/f'{leg}.csv')
        probe.get_logger().info(f'{leg} 足端轨迹：{results[leg]}')
    client.destroy()
    return {'passed': all(r['passed'] for r in results.values()), 'fixture': True,
            'settings': motion, 'legs': results}


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output', required=True, type=Path)
    parser.add_argument('--leg', choices=['FR', 'FL', 'RR', 'RL'])
    # launch 会附加 --ros-args，业务参数解析前先移除，保留给 rclpy.init。
    args = parser.parse_args(remove_ros_args()[1:])
    cfg, motion = configuration(), settings()
    prepared = prepare(cfg, motion)
    args.output.mkdir(parents=True, exist_ok=True)
    rclpy.init()
    probe = TrajectoryProbe(cfg)
    try:
        result = run(probe, prepared, motion, args.output, [args.leg] if args.leg else cfg['legs'])
        (args.output/'results.json').write_text(json.dumps(result, indent=2, ensure_ascii=False)+'\n')
        if not result['passed']:
            raise AssertionError('单腿轨迹验收未通过，请检查结果与 CSV')
    except Exception as error:
        probe.get_logger().error(str(error))
        raise
    finally:
        probe.destroy_node()
        rclpy.shutdown()
