"""阶段六平地规则集成测试驾驶器；不用于斜坡或台阶控制。"""
import argparse
import json
from pathlib import Path
import time
from typing import Any

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.utilities import remove_ros_args
from geometry_msgs.msg import Twist
from std_msgs.msg import String
from std_srvs.srv import SetBool

from go1_gazebo.model import configuration


class TaskDrive(Node):
    def __init__(self, bundle: Path) -> None:
        self.data = json.loads((bundle/'manifest.json').read_text())
        if self.data['scene'] != 'flat':
            raise ValueError('阶段六驾驶器只测试平地任务入口')
        super().__init__('terrain_test_drive', namespace=configuration()['namespace'],
                         parameter_overrides=[Parameter('use_sim_time', value=True)])
        self.latest: dict[str, Any] = {}
        self.create_subscription(String, 'stand/telemetry', self.on_sample, 1)
        self.publisher = self.create_publisher(Twist, 'cmd_vel', 1)

    def on_sample(self, message: String) -> None:
        try:
            self.latest = json.loads(message.data)
        except (ValueError, TypeError) as exc:
            self.get_logger().error(str(exc))

    def run(self) -> None:
        cfg = self.data['config']['smoke']
        deadline = time.monotonic()+self.data['config']['rules']['ready_wall_timeout']
        while not self.latest or self.latest.get('mode') != 'standing':
            if time.monotonic() > deadline:
                raise TimeoutError('等待行走节点站稳超时')
            rclpy.spin_once(self, timeout_sec=1/self.data['config']['rules']['monitor_rate'])
        client = self.create_client(SetBool, 'walk/select_trot')
        if not client.wait_for_service(timeout_sec=self.data['config']['rules']['ready_wall_timeout']):
            raise TimeoutError('步态选择服务未就绪')
        future = client.call_async(SetBool.Request(data=True))
        rclpy.spin_until_future_complete(self, future,
            timeout_sec=self.data['config']['rules']['ready_wall_timeout'])
        if not future.done() or not future.result().success:
            raise ValueError('对角步态选择失败')
        self.destroy_client(client)
        start = self.latest['time']
        while rclpy.ok():
            rclpy.spin_once(self, timeout_sec=1/self.data['config']['rules']['monitor_rate'])
            message = Twist()
            if (self.latest['time']-start > cfg['settle_seconds']
                    and self.latest['position'][0] < self.data['finish'][0]-cfg['brake_distance']):
                message.linear.x = cfg['speed']
            self.publisher.publish(message)


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument('--bundle', type=Path, required=True)
    args = parser.parse_args(remove_ros_args()[1:])
    rclpy.init()
    node = TaskDrive(args.bundle)
    try:
        node.run()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    except (ValueError, TimeoutError, RuntimeError) as exc:
        node.get_logger().error(f'测试驾驶器失败：{exc}')
        raise SystemExit(1) from exc
    finally:
        if rclpy.ok():
            node.publisher.publish(Twist())
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
