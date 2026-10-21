"""验收工具的轻量 ROS 数据采集；所有回调只缓存消息。"""
from collections import deque
import math
from typing import Any, Callable
import time
import xml.etree.ElementTree as ET

import rclpy
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import qos_profile_sensor_data
from rcl_interfaces.srv import GetParameters
from geometry_msgs.msg import Quaternion
from nav_msgs.msg import Odometry
from ros_gz_interfaces.msg import Contacts
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import Imu, JointState
from tf2_msgs.msg import TFMessage
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

from go1_gazebo.model import official_robot, validate_targets


class Probe(Node):
    def __init__(self, cfg: dict[str, Any]) -> None:
        super().__init__('go1_acceptance', namespace=cfg['namespace'],
                         parameter_overrides=[Parameter('use_sim_time', value=True)])
        self.cfg = cfg
        self.joints: dict[str, float] = {}
        self.imu: Imu | None = None
        self.imu_count = 0
        self.odom: Odometry | None = None
        self.sim_time: float | None = None
        self.contacts: dict[str, deque[Contacts]] = {leg: deque(maxlen=cfg['test']['history_size']) for leg in cfg['legs']}
        self.odom_history: deque[Odometry] = deque(maxlen=cfg['test']['history_size'])
        self.foot_surface_z: dict[str, list[float]] = {leg: [] for leg in cfg['legs']}
        self.foot_radii = {leg: float(official_robot().find(
            f"link[@name='{leg}_foot']/collision/geometry/sphere").get('radius')) for leg in cfg['legs']}
        # 真值和关节反馈均可达 1 kHz，缓冲需覆盖 Python 短时调度暂停。
        depth = cfg['test']['feedback_queue_depth']
        self.create_subscription(JointState, 'joint_states', self.on_joints, depth)
        self.create_subscription(Imu, 'imu', self.on_imu, qos_profile_sensor_data)
        self.create_subscription(Odometry, 'ground_truth/odometry', self.on_odom, 10)
        self.create_subscription(TFMessage, 'ground_truth/poses', self.on_poses, depth)
        self.create_subscription(Clock, '/clock', self.on_clock, 10)
        for leg in cfg['legs']:
            self.create_subscription(Contacts, f'contacts/{leg}',
                                     lambda message, key=leg: self.contacts[key].append(message), 10)
        self.publisher = self.create_publisher(
            JointTrajectory, 'joint_trajectory_controller/joint_trajectory', 10)

    def on_joints(self, message: JointState) -> None:
        self.joints = dict(zip(message.name, message.position))

    def on_imu(self, message: Imu) -> None:
        self.imu = message
        self.imu_count += 1

    def on_odom(self, message: Odometry) -> None:
        self.odom = message
        self.odom_history.append(message)

    def on_poses(self, message: TFMessage) -> None:
        # 接触 depths 在 Fortress/DART 中为空，改用时间对齐的真实足端球几何。
        if self.odom is None:
            return
        stamp = self.odom.header.stamp
        body_time = stamp.sec + stamp.nanosec * 1e-9
        q = self.odom.pose.pose.orientation
        for transform in message.transforms:
            child = transform.child_frame_id.split('/')[-1]
            if not child.endswith('_foot') or child[:-5] not in self.foot_surface_z:
                continue
            stamp = transform.header.stamp
            if abs(stamp.sec + stamp.nanosec * 1e-9 - body_time) > self.cfg['test']['maximum_sync_error']:
                continue
            leg = child[:-5]
            p = transform.transform.translation
            rotated_z = 2 * (q.x*q.z-q.w*q.y)*p.x + 2 * (q.y*q.z+q.w*q.x)*p.y
            rotated_z += (1-2*(q.x*q.x+q.y*q.y))*p.z
            self.foot_surface_z[leg].append(self.odom.pose.pose.position.z + rotated_z - self.foot_radii[leg])

    def on_clock(self, message: Clock) -> None:
        self.sim_time = message.clock.sec + message.clock.nanosec * 1e-9

    def spin_for(self, duration: float, sample: Callable[[], None] | None = None) -> None:
        end = time.monotonic() + duration
        while time.monotonic() < end:
            rclpy.spin_once(self, timeout_sec=0.01)
            if sample is not None:
                sample()

    def wait_ready(self) -> None:
        end = time.monotonic() + self.cfg['test']['timeout_seconds']
        while time.monotonic() < end:
            if set(self.cfg['joints']) <= self.joints.keys() and self.publisher.get_subscription_count():
                return
            rclpy.spin_once(self, timeout_sec=0.05)
        raise TimeoutError('关节状态或轨迹订阅尚未就绪')

    def require_fixture(self, expected: bool) -> None:
        # 从实际运行节点读取模型，防止把固定机身的测试误记为自由落地。
        client = self.create_client(GetParameters, 'robot_state_publisher/get_parameters')
        timeout = self.cfg['test']['timeout_seconds']
        if not client.wait_for_service(timeout_sec=timeout):
            raise TimeoutError('模型参数服务未就绪')
        request = GetParameters.Request(names=['robot_description'])
        future = client.call_async(request)
        rclpy.spin_until_future_complete(self, future, timeout_sec=timeout)
        if not future.done() or future.result() is None:
            raise TimeoutError('读取运行中模型超时')
        robot = ET.fromstring(future.result().values[0].string_value)
        present = robot.find("joint[@name='test_fixture']") is not None
        self.destroy_client(client)
        if present != expected:
            raise ValueError('当前模型的机身固定方式与验收模式不一致')

    def command(self, positions: dict[str, float], duration: float) -> None:
        # 发布前校验官方限位；消息顺序固定采用统一关节映射。
        validate_targets(positions, self.cfg)
        if not math.isfinite(duration) or duration <= 0:
            raise ValueError('轨迹时长必须为正的有限数值')
        message = JointTrajectory(joint_names=list(self.cfg['joints']))
        point = JointTrajectoryPoint(positions=[positions[name] for name in message.joint_names])
        point.time_from_start.sec = int(duration)
        point.time_from_start.nanosec = round((duration % 1) * 1e9)
        message.points = [point]
        self.publisher.publish(message)


def tilt(orientation: Quaternion) -> float:
    # 四元数旋转后的机身 z 轴与世界 z 轴夹角，不受偏航影响。
    z = 1 - 2 * (orientation.x ** 2 + orientation.y ** 2)
    return math.acos(max(-1.0, min(1.0, z)))
