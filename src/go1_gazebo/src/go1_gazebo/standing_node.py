"""Humble 生命周期站立节点；200 Hz 生成目标和前馈，原生插件执行关节 PD。"""
import json
from typing import Any, Callable

import numpy as np

import rclpy
from rclpy.executors import ExternalShutdownException, SingleThreadedExecutor
from rclpy.lifecycle import LifecycleNode, State, TransitionCallbackReturn
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import qos_profile_sensor_data
from rclpy.signals import SignalHandlerOptions
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Imu, JointState
from std_msgs.msg import Float64MultiArray, String
from std_srvs.srv import Trigger

from go1_gazebo.model import configuration, official_robot
from go1_gazebo.contact_feedback import ContactMessage, contact_pairs, contact_source
from go1_gazebo.standing_core import Feedback, StandingCore, rotation, settings
from go1_gazebo.stop_signals import StopSignals


def xyz(value: Any) -> np.ndarray:
    return np.array([value.x, value.y, value.z])


def quaternion(value: Any) -> np.ndarray:
    return np.array([value.x, value.y, value.z, value.w])


def stamp_seconds(message: Any) -> float:
    return message.header.stamp.sec+message.header.stamp.nanosec*1e-9


def contact_present(message: ContactMessage | None, now: float, cfg: dict[str, Any]) -> bool:
    # 原生 Contact 离地时静默；仅保留近期地面碰撞，排除脚碰到自身连杆。
    if message is None or abs(now-stamp_seconds(message)) > cfg['contact_timeout']:
        return False
    prefixes = tuple(cfg['ground_collision_prefixes'])
    return any(first.startswith(prefixes) or second.startswith(prefixes) for first, second in contact_pairs(message))


class StandingNode(LifecycleNode):
    def __init__(self, name: str = 'standing') -> None:
        cfg = configuration()
        super().__init__(name, namespace=cfg['namespace'],
                         parameter_overrides=[Parameter('use_sim_time', value=True)])
        self.cfg, self.tuning = cfg, settings()
        self.names = list(cfg['joints'])
        self.core = StandingCore(official_robot(), self.names, self.tuning)
        self.joints: JointState | None = None
        self.imu: Imu | None = None
        self.odom: Odometry | None = None
        self.contact_messages: dict[str, ContactMessage] = {}
        self.enabled, self.auto_activate = False, True
        self.last_telemetry = 0.0
        self.last_mode = ''
        self.duplicate_control_ticks = 0
        self.native: list[float] = []
        # 普通发布器允许 inactive/保护时输出阻尼，避免旧力矩一直保留。
        self.command = Node.create_publisher(self, Float64MultiArray, 'joint_effort_controller/commands', 1)
        self.telemetry = Node.create_publisher(self, String, 'stand/telemetry', 10)
        self.create_subscription(JointState, 'joint_states', self.on_joints, 1)
        self.create_subscription(Imu, 'imu', self.on_imu, qos_profile_sensor_data)
        self.create_subscription(Odometry, 'ground_truth/odometry', self.on_odom, 1)
        self.create_subscription(Float64MultiArray, 'joint_effort_controller/state', self.on_native, 1)
        for leg in cfg['legs']:
            # 直接使用当前仿真器的原生消息，接触门限保持原值。
            message_type, topic = contact_source(cfg, f'contacts/{leg}')
            self.create_subscription(message_type, topic,
                lambda message, key=leg: self.contact_messages.__setitem__(key, message), 1)
        self.create_service(Trigger, 'stand/protect', self.on_protect)
        self.create_service(Trigger, 'stand/reset', self.on_reset)
        self.timer = self.create_timer(1/self.tuning['control_rate'], self.tick)

    def on_joints(self, message: JointState) -> None:
        self.joints = message

    def on_imu(self, message: Imu) -> None:
        self.imu = message

    def on_odom(self, message: Odometry) -> None:
        self.odom = message

    def on_native(self, message: Float64MultiArray) -> None:
        self.native = list(message.data)

    def on_configure(self, state: State) -> TransitionCallbackReturn:
        self.get_logger().info('配置完成：1 kHz 原生 PD；IMU 姿态、真值高度/水平位置反馈')
        return TransitionCallbackReturn.SUCCESS

    def feedback(self) -> tuple[Feedback, float]:
        if self.joints is None or self.imu is None or self.odom is None:
            raise ValueError('等待完整关节、IMU 和里程计反馈')
        j, i, o = self.joints, self.imu, self.odom
        if set(j.name) != set(self.names) or any(len(values) != len(self.names)
                for values in (j.name, j.position, j.velocity, j.effort)):
            raise ValueError('关节反馈映射不完整')
        indices = [j.name.index(name) for name in self.names]
        imu_rotation = rotation(quaternion(i.orientation))
        odom_rotation = rotation(quaternion(o.pose.pose.orientation))
        now = self.get_clock().now().nanoseconds*1e-9
        state = Feedback(np.asarray(j.position)[indices], np.asarray(j.velocity)[indices],
            xyz(o.pose.pose.position), odom_rotation @ xyz(o.twist.twist.linear),
            imu_rotation, xyz(i.angular_velocity),
            np.array([contact_present(self.contact_messages.get(leg), now, self.cfg)
                      for leg in self.cfg['legs']], dtype=float))
        stamps = [stamp_seconds(m) for m in (j, i, o)]
        age = now-min(stamps) if len(self.contact_messages) == len(self.cfg['legs']) else float('inf')
        state.validate()
        return state, age

    def on_activate(self, state: State) -> TransitionCallbackReturn:
        try:
            feedback, age = self.feedback()
            if age < 0 or age > self.tuning['sensor_timeout'] or not self.command.get_subscription_count():
                raise ValueError('传感器或 effort 控制器未就绪')
            if self.core.mode == 'protected' and not self.core.can_reset(feedback):
                raise ValueError('生命周期重新激活拒绝：需先扶正、四足支撑且低速')
            self.core.start(feedback, self.get_clock().now().nanoseconds*1e-9)
            self.enabled, self.auto_activate = True, False
            self.get_logger().info('激活自由机身站立')
            return TransitionCallbackReturn.SUCCESS
        except ValueError as exc:
            self.get_logger().error(str(exc))
            return TransitionCallbackReturn.FAILURE

    def on_deactivate(self, state: State) -> TransitionCallbackReturn:
        self.enabled, self.auto_activate = False, False
        self.core.protect('lifecycle_deactivated')
        # 停止心跳后由原生看门狗接管；显式重新激活也必须通过安全复位检查。
        self.command.publish(Float64MultiArray(data=[0.0]*25))
        return TransitionCallbackReturn.SUCCESS

    def on_shutdown(self, state: State) -> TransitionCallbackReturn:
        self.command.publish(Float64MultiArray(data=[0.0]*25))
        return TransitionCallbackReturn.SUCCESS

    def on_protect(self, request: Trigger.Request, response: Trigger.Response) -> Trigger.Response:
        self.core.protect('requested')
        response.success, response.message = True, 'protected：限幅阻尼；必须显式复位'
        return response

    def on_reset(self, request: Trigger.Request, response: Trigger.Response) -> Trigger.Response:
        try:
            state, age = self.feedback()
            if self.core.mode != 'protected':
                raise ValueError('当前不在保护状态')
            if not self.enabled or age > self.tuning['sensor_timeout'] or not self.core.can_reset(state):
                raise ValueError('复位拒绝：需 active、新鲜反馈、扶正且至少三足接触、低速')
            self.core.start(state, self.get_clock().now().nanoseconds*1e-9)
            response.success, response.message = True, 'rising：从当前姿态重新平滑站立'
        except ValueError as exc:
            response.success, response.message = False, str(exc)
            self.get_logger().warning(str(exc))
        return response

    def publish_telemetry(self, state: Feedback, now: float, age: float,
                          effort: np.ndarray, raw: np.ndarray) -> None:
        # 世界时间回退后仍需发布保护原因，不能等旧时间追上才恢复遥测。
        if now < self.last_telemetry:
            self.last_telemetry = now-1/self.tuning['telemetry_rate']
        if now-self.last_telemetry < 1/self.tuning['telemetry_rate']:
            return
        self.last_telemetry = now
        data = dict(time=now, mode=self.core.mode, reason=self.core.reason, age=age,
            duplicate_control_ticks=self.duplicate_control_ticks,
            position=state.position.tolist(), angles=state.angles.tolist(), tilt=state.tilt,
            height_reference=self.core.height_reference, contacts=state.contacts.tolist(),
            q=state.q.tolist(), dq=state.dq.tolist(), target=self.core.target.tolist(),
            effort=effort.tolist(), raw_effort=raw.tolist(),
            native_time=self.native[0] if len(self.native) == 26 else now,
            native_mode=self.native[1] if len(self.native) == 26 else -1.0,
            measured_effort=[self.joints.effort[self.joints.name.index(n)] for n in self.names])
        # 行走节点只追加步态字段，共用传感器、保护及原生力矩观测。
        data.update(self.telemetry_fields(state))
        self.telemetry.publish(String(data=json.dumps(data, allow_nan=False)))

    def telemetry_fields(self, state: Feedback) -> dict[str, Any]:
        return {}

    def control_message(self, feedforward: np.ndarray) -> list[float]:
        return [float(self.core.mode != 'protected'), *self.core.target, *feedforward]

    def tick(self) -> None:
        try:
            state, age = self.feedback()
            now = self.get_clock().now().nanoseconds*1e-9
            # DDS 时钟更新与定时器唤醒可能给出相同 ROS 时刻；跳过重复采样，不伪造 dt。
            if self.core.mode != 'waiting' and now == self.core.last_time:
                self.duplicate_control_ticks += 1
                return
            # 传感器与 /clock 分属不同话题，短暂超前时等下一拍，不使用未来反馈；真正倒时仍交给保护。
            if age < 0 and now >= self.core.last_time and age >= -1/self.tuning['control_rate']:
                return
            if self.auto_activate and age <= self.tuning['sensor_timeout'] and self.command.get_subscription_count():
                self.trigger_activate()
                return
            if self.core.mode == 'waiting':
                return
            feedforward = self.core.step(state, now, age)
            message = self.control_message(feedforward)
            if self.enabled:
                self.command.publish(Float64MultiArray(data=message))
            raw = np.array(self.native[2:14]) if len(self.native) == 26 else np.zeros(12)
            effort = np.array(self.native[14:26]) if len(self.native) == 26 else np.zeros(12)
            self.publish_telemetry(state, now, age, effort, raw)
            if self.core.mode != self.last_mode:
                # 记录保护触发帧的反馈年龄，避免低频遥测遗漏短暂超时或未来时间戳。
                self.get_logger().info(f'{self.core.mode}: {self.core.reason}; feedback_age={age:.9f}')
                self.last_mode = self.core.mode
        except (ValueError, IndexError, FloatingPointError) as exc:
            if self.core.mode == 'waiting':
                return
            # 无效反馈禁止继续使用旧 PD 输出，零力矩也通过正常发布边界发送。
            self.core.protect('invalid_feedback')
            self.command.publish(Float64MultiArray(data=[0.0]*25))
            self.get_logger().error(f'站立保护：{exc}', throttle_duration_sec=1.0)


def run_control_node(factory: Callable[[], StandingNode]) -> None:
    # Humble 默认信号处理异步关闭 context；控制节点改在主线程按顺序释放。
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    with StopSignals() as signals:
        node = factory()
        executor = SingleThreadedExecutor()
        executor.add_node(node)
        node.trigger_configure()
        try:
            while rclpy.ok() and not signals.requested:
                # 有界墙钟等待也覆盖 Gazebo 已停、/clock 不再推进的退出阶段。
                executor.spin_once(timeout_sec=node.tuning['sensor_timeout'])
        except (KeyboardInterrupt, ExternalShutdownException):
            pass
        finally:
            if rclpy.ok():
                node.command.publish(Float64MultiArray(data=[0.0]*25))
            executor.shutdown()
            node.destroy_node()
            if rclpy.ok():
                rclpy.shutdown()


def main() -> None:
    run_control_node(StandingNode)
