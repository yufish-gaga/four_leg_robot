"""纵向 cmd_vel 与站稳切换步态；继承生命周期、传感器和保护服务。"""
from typing import Any

import numpy as np

from geometry_msgs.msg import Twist
from std_srvs.srv import SetBool

from go1_gazebo.locomotion_core import LocomotionCore, settings
from go1_gazebo.model import official_robot
from go1_gazebo.standing_core import Feedback
from go1_gazebo.standing_node import StandingNode, run_control_node, stamp_seconds


class LocomotionNode(StandingNode):
    def __init__(self) -> None:
        super().__init__('locomotion')
        self.core = LocomotionCore(official_robot(), self.names, self.tuning, settings())
        self.create_subscription(Twist, 'cmd_vel', self.on_velocity, 1)
        self.create_service(SetBool, 'walk/select_trot', self.select_gait)

    def on_velocity(self, message: Twist) -> None:
        now = self.get_clock().now().nanoseconds*1e-9
        values = [message.linear.x, message.linear.y, message.linear.z,
                  message.angular.x, message.angular.y, message.angular.z]
        try:
            self.core.receive(values, now)
        except ValueError as exc:
            self.core.receive([0.]*6, now)
            self.get_logger().warning(f'拒绝速度指令并减速：{exc}', throttle_duration_sec=1.)

    def select_gait(self, request: SetBool.Request, response: SetBool.Response) -> SetBool.Response:
        try:
            if self.core.mode != 'standing' or self.core.gait is None:
                raise ValueError('需先完成起立并站稳')
            # 相位已停不等于机身已停，切换还需实际速度达标。
            if np.linalg.norm(self.core.feedback_state.velocity) > self.core.walking['gait_switch_speed']:
                raise ValueError('机身仍在运动，暂不切换步态')
            self.core.gait.switch(request.data)
            response.success, response.message = True, self.core.gait.kind
        except ValueError as exc:
            response.success, response.message = False, str(exc)
            self.get_logger().warning(str(exc))
        return response

    def telemetry_fields(self, state: Feedback) -> dict[str, Any]:
        gait = self.core.gait
        command_age = self.core.last_time-self.core.command_stamp
        return dict(velocity=state.velocity.tolist(), command=self.core.commanded,
            command_age=command_age, command_timed_out=command_age > self.core.walking['command_timeout'],
            filtered_velocity=self.core.speed, gait=gait.kind if gait else 'crawl',
            motion_state=gait.state if gait else 'rising', phase=gait.phase if gait else 0.,
            # 记录零速整理进度，确认交接时四足都已完成新落脚。
            capture_pending=gait.capture.astype(int).tolist() if gait else [0]*4,
            planned_contacts=(~gait.active).astype(int).tolist() if gait else [1]*4,
            desired_feet=gait.feet.tolist() if gait else self.core.world_feet(state).tolist(),
            actual_feet=self.core.world_feet(state).tolist(), target_velocity=self.core.target_velocity.tolist(),
            contact_ages=[self.core.last_time-stamp_seconds(self.contact_messages[leg])
                          if leg in self.contact_messages else None for leg in self.cfg['legs']])

    def control_message(self, feedforward: np.ndarray) -> list[float]:
        # 追加关节速度供原生 D 项使用；旧站立命令仍保持 25 项协议。
        return [*super().control_message(feedforward), *self.core.target_velocity]


def main() -> None:
    # 与站立、斜坡共用同一条串行关闭路径。
    run_control_node(LocomotionNode)
