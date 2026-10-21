"""统一任务记录入口；生命周期回调只缓存消息，落盘在执行循环结束后完成。"""
import argparse
import csv
import hashlib
import json
import math
from pathlib import Path
import time
from typing import Any

import rclpy
from rclpy.clock import Clock, ClockType
from rclpy.lifecycle import LifecycleNode, State, TransitionCallbackReturn
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.utilities import remove_ros_args
from nav_msgs.msg import Odometry
from std_msgs.msg import String

from go1_gazebo.model import configuration
from go1_gazebo.standing_core import rotation
from go1_gazebo.standing_node import quaternion, stamp_seconds
from go1_gazebo.task_rules import TaskJudge


class TaskMonitor(LifecycleNode):
    def __init__(self, bundle: Path) -> None:
        self.data = json.loads((bundle/'manifest.json').read_text())
        if hashlib.sha256((bundle/'world.sdf').read_bytes()).hexdigest() != self.data['sdf_sha256']:
            raise ValueError('场景 SDF 与 manifest 指纹不一致')
        super().__init__('terrain_task', namespace=configuration()['namespace'],
                         parameter_overrides=[Parameter('use_sim_time', value=True)])
        self.judge = TaskJudge(self.data)
        self.odom: Odometry | None = None
        self.telemetry: dict[str, Any] = {}
        self.rows: list[dict[str, Any]] = []
        self.enabled = False
        self.wall_start = self.wall_progress = time.monotonic()
        self.last_sim: float | None = None
        self.create_subscription(Odometry, 'ground_truth/odometry', self.on_odom, 1)
        self.create_subscription(String, 'stand/telemetry', self.on_telemetry, 1)
        self.status = Node.create_publisher(self, String, 'task/status', 10)
        # 墙钟定时器也能在 /clock 停滞时输出明确的基础设施失败。
        self.timer = self.create_timer(1/self.judge.rules['monitor_rate'], self.tick,
            clock=Clock(clock_type=ClockType.STEADY_TIME))

    def on_configure(self, state: State) -> TransitionCallbackReturn:
        self.get_logger().info('任务规则已加载；等待起点内站稳，结果以 results.json 为准')
        return TransitionCallbackReturn.SUCCESS

    def on_activate(self, state: State) -> TransitionCallbackReturn:
        self.enabled = True
        return TransitionCallbackReturn.SUCCESS

    def on_deactivate(self, state: State) -> TransitionCallbackReturn:
        self.enabled = False
        self.judge.fail('deactivated', self.last_sim)
        return TransitionCallbackReturn.SUCCESS

    def on_odom(self, message: Odometry) -> None:
        self.odom = message

    def on_telemetry(self, message: String) -> None:
        try:
            self.telemetry = json.loads(message.data)
        except (ValueError, TypeError) as exc:
            self.judge.fail('invalid_telemetry', self.last_sim)
            self.get_logger().error(str(exc))

    def tick(self) -> None:
        if not self.enabled or self.judge.done:
            return
        try:
            self.evaluate()
            self.status.publish(String(data=json.dumps(self.judge.result(), allow_nan=False)))
        except (ValueError, KeyError, TypeError, AttributeError) as exc:
            self.judge.fail('invalid_feedback', self.last_sim)
            self.get_logger().error(f'任务反馈异常：{exc}')

    def evaluate(self) -> None:
        wall, now = time.monotonic(), self.get_clock().now().nanoseconds*1e-9
        rules = self.judge.rules
        if self.last_sim is None or now != self.last_sim:
            self.wall_progress = wall
        self.last_sim = now
        if self.judge.state == 'waiting' and wall-self.wall_start > rules['ready_wall_timeout']:
            self.judge.fail('start_not_ready', now)
        elif self.judge.state == 'running' and wall-self.wall_progress > rules['stall_wall_timeout']:
            self.judge.fail('clock_stalled', now)
        if self.odom is None or not self.telemetry:
            if self.judge.state == 'running':
                self.judge.fail('missing_feedback', now)
            return
        o, t = self.odom, self.telemetry
        p, v = o.pose.pose.position, o.twist.twist.linear
        # 复用控制器的四元数有效性检查，NaN 或零四元数不能被夹角限幅掩盖。
        orientation = rotation(quaternion(o.pose.pose.orientation))
        sample = dict(time=now, position=[p.x, p.y, p.z], velocity=[v.x, v.y, v.z],
            tilt=math.acos(max(-1., min(1., float(orientation[2, 2])))), mode=t['mode'],
            age=max(now-stamp_seconds(o), now-t['time']), contacts=t['contacts'],
            motion_state=t.get('motion_state', 'standing'))
        self.judge.update(sample)
        self.rows.append(dict(sample, state=self.judge.state, reason=self.judge.reason))


def save_result(output: Path, result: dict[str, Any], rows: list[dict[str, Any]]) -> None:
    output.mkdir(parents=True, exist_ok=True)
    if rows:
        with (output/'telemetry.csv').open('w') as stream:
            writer = csv.DictWriter(stream, fieldnames=list(rows[0]))
            writer.writeheader()
            writer.writerows({k: json.dumps(v) if isinstance(v, list) else v for k, v in row.items()} for row in rows)
    (output/'results.json').write_text(json.dumps(result, indent=2, allow_nan=False)+'\n')


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument('--bundle', type=Path, required=True)
    args = parser.parse_args(remove_ros_args()[1:])
    if (args.bundle/'results.json').exists():
        raise ValueError('该目录已有验收结果，请生成新场景目录')
    rclpy.init()
    node = TaskMonitor(args.bundle)
    node.trigger_configure()
    node.trigger_activate()
    try:
        while rclpy.ok() and not node.judge.done:
            rclpy.spin_once(node, timeout_sec=1/node.judge.rules['monitor_rate'])
    except KeyboardInterrupt:
        node.judge.fail('cancelled', node.last_sim)
    finally:
        if not node.judge.done:
            node.judge.fail('shutdown', node.last_sim)
        save_result(args.bundle, dict(node.judge.result(), manifest=node.data), node.rows)
        node.get_logger().info(str(node.judge.result()))
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    if node.judge.state != 'passed':
        raise SystemExit(1)
