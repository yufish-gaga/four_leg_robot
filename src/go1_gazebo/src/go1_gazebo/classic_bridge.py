"""Classic 原生接触/连杆真值桥接；仅转换消息，不计算或伪造物理状态。"""
from typing import Any

import numpy as np

import rclpy
from rclpy.node import Node
from rclpy.clock import Clock, ClockType
from rclpy.executors import ExternalShutdownException, SingleThreadedExecutor
from rclpy.signals import SignalHandlerOptions
from rclpy.qos import qos_profile_sensor_data
from gazebo_msgs.msg import ContactsState, LinkStates
from gazebo_msgs.srv import ApplyLinkWrench, LinkRequest
from controller_manager_msgs.srv import ListControllers, SwitchController
from std_srvs.srv import Empty
from geometry_msgs.msg import Quaternion, TransformStamped
from nav_msgs.msg import Odometry
from ros_gz_interfaces.msg import Contact, Contacts, Entity, EntityWrench
from tf2_msgs.msg import TFMessage

from go1_gazebo.model import configuration
from go1_gazebo.standing_core import rotation
from go1_gazebo.stop_signals import StopSignals


class ClassicBridge(Node):
    def __init__(self) -> None:
        cfg = configuration()
        super().__init__('classic_bridge', namespace=cfg['namespace'])
        self.cfg = cfg
        self.declare_parameter('collision_monitor', False)
        self.odom = self.create_publisher(Odometry, 'ground_truth/odometry', 10)
        self.poses = self.create_publisher(TFMessage, 'ground_truth/poses', 10)
        self.probes = self.create_publisher(TFMessage, 'terrain/probes', 10)
        self.create_subscription(LinkStates, 'classic/link_states', self.on_states, qos_profile_sensor_data)
        names = ['contacts/'+leg for leg in cfg['legs']]
        if self.get_parameter('collision_monitor').value:
            names += ['collisions/'+link for link in ['trunk']+[f'{leg}_{part}'
                      for leg in cfg['legs'] for part in ('thigh', 'calf')]]
        self.contacts = {name: self.create_publisher(Contacts, name, 10) for name in names}
        for name in names:
            self.create_subscription(ContactsState, 'classic/'+name,
                lambda message, key=name: self.on_contact(message, key), qos_profile_sensor_data)
        # 扰动试验也走 Classic 原生世界服务，不修改模型位姿或提供额外支撑。
        self.apply = self.create_client(ApplyLinkWrench, '/apply_link_wrench')
        self.clear = self.create_client(LinkRequest, '/clear_link_wrenches')
        self.create_subscription(EntityWrench, 'test/wrench', self.on_wrench, 10)
        self.create_subscription(Entity, 'test/clear_wrench', self.on_clear, 10)
        self.declare_parameter('startup_controllers', ['joint_state_broadcaster'])
        self.declare_parameter('auto_start', True)
        self.list_controllers = self.create_client(ListControllers, 'controller_manager/list_controllers')
        self.switch_controllers = self.create_client(SwitchController, 'controller_manager/switch_controller')
        self.unpause = self.create_client(Empty, '/unpause_physics')
        self.start_future = None
        # 控制器配置就绪后才释放物理时间，避免加载插件期间机器人先坠落。
        self.start_timer = self.create_timer(cfg['classic']['startup_poll_seconds'], self.start_physics,
            clock=Clock(clock_type=ClockType.STEADY_TIME))

    def start_physics(self) -> None:
        if not self.get_parameter('auto_start').value and self.get_clock().now().nanoseconds == 0:
            return
        try:
            if self.start_future is None:
                if self.list_controllers.service_is_ready():
                    self.start_future = self.list_controllers.call_async(ListControllers.Request())
            elif self.start_future.done():
                states = self.start_future.result().controller
                expected = set(self.get_parameter('startup_controllers').value)
                ready = {c.name for c in states if c.state in ('inactive', 'active')}
                self.start_future = None
                if expected <= ready and self.unpause.service_is_ready():
                    # 切换请求先入队再释放物理，避免暂停时等待控制更新造成死锁。
                    request = SwitchController.Request(activate_controllers=list(expected),
                        strictness=SwitchController.Request.STRICT, activate_asap=True)
                    request.timeout.sec = int(self.cfg['paused_controller_timeout'])
                    self.switch_controllers.call_async(request).add_done_callback(self.service_done)
                    if self.get_parameter('auto_start').value:
                        self.unpause.call_async(Empty.Request()).add_done_callback(self.service_done)
                    self.start_timer.cancel()
                    self.get_logger().info('Classic 控制器配置就绪，开始真实物理仿真')
        except (ValueError, RuntimeError, AttributeError) as exc:
            self.get_logger().error(f'Classic 启动物理失败：{exc}')

    def on_contact(self, message: ContactsState, name: str) -> None:
        try:
            # 控制器走原生接触；无人采集旧接口时不重复转换和序列化。
            if not self.contacts[name].get_subscription_count():
                return
            result = Contacts(header=message.header)
            for state in message.states:
                contact = Contact(positions=state.contact_positions, normals=state.contact_normals, depths=state.depths)
                contact.collision1.name, contact.collision2.name = state.collision1_name, state.collision2_name
                result.contacts.append(contact)
            self.contacts[name].publish(result)
        except (ValueError, TypeError, AttributeError) as exc:
            self.get_logger().error(f'Classic 接触转换失败：{exc}')

    def on_states(self, message: LinkStates) -> None:
        try:
            if len(message.name) != len(message.pose) or len(message.name) != len(message.twist):
                raise ValueError('连杆真值数组长度不一致')
            base = self.cfg['model_name']+'::base'
            if base not in message.name:
                return
            index = message.name.index(base)
            pose, twist = message.pose[index], message.twist[index]
            q = pose.orientation
            matrix = rotation(np.array([q.x, q.y, q.z, q.w]))
            stamp = self.get_clock().now().to_msg()
            odom = Odometry()
            odom.header.stamp, odom.header.frame_id, odom.child_frame_id = stamp, 'world', 'base'
            odom.pose.pose = pose
            # 现有控制器按机身坐标读取 twist，Classic LinkStates 给出的是世界坐标。
            for attr in ('linear', 'angular'):
                value = getattr(twist, attr)
                local = matrix.T@np.array([value.x, value.y, value.z])
                output = getattr(odom.twist.twist, attr)
                output.x, output.y, output.z = map(float, local)
            self.odom.publish(odom)
            self.publish_poses(message, pose, matrix, stamp)
        except (ValueError, TypeError, AttributeError) as exc:
            self.get_logger().error(f'Classic 真值转换失败：{exc}')

    def publish_poses(self, message: LinkStates, body: Any, matrix: np.ndarray, stamp: Any) -> None:
        origin = body.position
        poses, probes = TFMessage(), TFMessage()
        for name, pose in zip(message.name, message.pose):
            # 验收需要真实足端，省去其余连杆的重复 TF，避免接触回调排队。
            if name.startswith(self.cfg['model_name']+'::') and not name.endswith('_foot'):
                continue
            target = poses if name.startswith(self.cfg['model_name']+'::') else probes
            if target is probes and not name.startswith('terrain_probes::probe_'):
                continue
            transform = TransformStamped()
            transform.header.stamp = stamp
            transform.header.frame_id = self.cfg['model_name'] if target is poses else 'world'
            transform.child_frame_id = name.replace('::', '/')
            p = pose.position
            xyz = np.array([p.x, p.y, p.z])
            if target is poses:
                xyz = matrix.T@(xyz-np.array([origin.x, origin.y, origin.z]))
            value = transform.transform.translation
            value.x, value.y, value.z = map(float, xyz)
            transform.transform.rotation = Quaternion(x=pose.orientation.x, y=pose.orientation.y,
                z=pose.orientation.z, w=pose.orientation.w)
            if target is poses:
                # 四元数也转换到机身坐标，不能把世界姿态误标为局部姿态。
                b, f = body.orientation, pose.orientation
                bv, fv = np.array([b.x, b.y, b.z]), np.array([f.x, f.y, f.z])
                local = b.w*fv-f.w*bv-np.cross(bv, fv)
                q = transform.transform.rotation
                q.x, q.y, q.z = map(float, local)
                q.w = float(b.w*f.w+bv@fv)
            target.transforms.append(transform)
        self.poses.publish(poses)
        self.probes.publish(probes)

    def on_wrench(self, message: EntityWrench) -> None:
        request = ApplyLinkWrench.Request()
        request.link_name = self.cfg['model_name']+'::base'
        request.reference_frame = 'world'
        request.wrench = message.wrench
        request.duration.sec = -1
        self.call_service(self.apply, request)

    def on_clear(self, message: Entity) -> None:
        self.call_service(self.clear, LinkRequest.Request(link_name=self.cfg['model_name']+'::base'))

    def call_service(self, client: Any, request: Any) -> None:
        if not client.service_is_ready():
            self.get_logger().error(f'Classic 原生施力服务未就绪：{client.srv_name}')
            return
        client.call_async(request).add_done_callback(self.service_done)

    def service_done(self, future: Any) -> None:
        try:
            result = future.result()
            if hasattr(result, 'success') and not result.success:
                raise ValueError(result.status_message)
            if hasattr(result, 'ok') and not result.ok:
                raise ValueError('控制器成组激活失败')
        except (ValueError, RuntimeError) as exc:
            self.get_logger().error(f'Classic 原生施力服务失败：{exc}')


def main() -> None:
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    with StopSignals() as signals:
        node = ClassicBridge()
        executor = SingleThreadedExecutor()
        executor.add_node(node)
        try:
            # 不异步关闭 context，也不在 C++ take_message 期间抛出 KeyboardInterrupt。
            while rclpy.ok() and not signals.requested:
                executor.spin_once(timeout_sec=node.cfg['classic']['startup_poll_seconds'])
        except (KeyboardInterrupt, ExternalShutdownException):
            # ROS2 收到正常关闭请求时执行器可能先退出；只处理这两类终止，不吞运行期异常。
            if rclpy.ok():
                node.get_logger().info('Classic 桥接收到关闭请求，清理节点')
        finally:
            executor.shutdown()
            node.destroy_node()
            if rclpy.ok():
                rclpy.shutdown()
