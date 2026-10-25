"""台阶生命周期入口与碰撞监测，沿用原有速度及保护接口。"""
import argparse
import hashlib
import json
from pathlib import Path
from typing import Any

from rclpy.utilities import remove_ros_args

from go1_gazebo.locomotion_node import LocomotionNode
from go1_gazebo.contact_feedback import ContactMessage, contact_pairs, contact_source
from go1_gazebo.model import official_robot
from go1_gazebo.slope_node import SlopeNode
from go1_gazebo.stairs_core import StairsCore
from go1_gazebo.standing_core import Feedback
from go1_gazebo.standing_node import contact_present, run_control_node


class StairsNode(SlopeNode):
    def __init__(self, bundle: Path) -> None:
        LocomotionNode.__init__(self)
        data = json.loads((bundle/'manifest.json').read_text())
        if hashlib.sha256((bundle/'world.sdf').read_bytes()).hexdigest() != data['sdf_sha256']:
            raise ValueError('台阶 manifest 与实际 SDF 指纹不一致')
        self.core = StairsCore(official_robot(), self.names, self.tuning, data)
        self.collision_events: list[dict[str, Any]] = []
        for link in ['trunk']+[f'{leg}_{part}' for leg in self.cfg['legs'] for part in ('thigh', 'calf')]:
            message_type, topic = contact_source(self.cfg, f'collisions/{link}')
            self.create_subscription(message_type, topic,
                lambda message, key=link: self.on_collision(message, key), 1)

    def on_collision(self, message: ContactMessage, link: str) -> None:
        try:
            now = self.get_clock().now().nanoseconds*1e-9
            if self.core.mode == 'standing' and contact_present(message, now, self.cfg):
                self.collision_events.append(dict(time=now, link=link,
                    pairs=contact_pairs(message)))
                self.core.protect('body_or_leg_collision:'+link)
                self.get_logger().error(f'台阶非足端碰撞：{link}')
        except (ValueError, TypeError) as exc:
            self.core.protect('invalid_collision_feedback')
            self.get_logger().error(str(exc))

    def telemetry_fields(self, state: Feedback) -> dict[str, Any]:
        values = SlopeNode.telemetry_fields(self, state)
        gait = self.core.gait
        # 固定遥测字段使从起立到失败的 CSV 保持同一结构。
        values.update(com=self.core.com.tolist(), stairs_stage=gait.stage if gait else 'rising',
            stairs_leg=gait.leg if gait else -1, support_margin=gait.margin if gait else 0.,
            # 区分新足自身承重计时与四足稳定计时，便于定位落脚等待。
            touchdown_stable=gait.touchdown_stable if gait else 0.,
            landing_stable=gait.landing_stable if gait else 0.,
            event_id=gait.event_id if gait else 0, stair_event=json.dumps(gait.event if gait else {}),
            lifts=gait.lift_count if gait else 0, touchdowns=gait.touchdown_count if gait else 0,
            early_touchdowns=gait.early_count if gait else 0, collision_count=len(self.collision_events),
            collision_events=json.dumps(self.collision_events))
        # 记录恢复压力指令，接触反馈仍来自原传感器；不能把指令当实测承重。
        values['landing_blend_elapsed'] = getattr(gait, 'landing_blend_elapsed', 0.)
        values['support_preview_fraction'] = getattr(gait, 'support_preview_fraction', 0.)
        # 起脚姿态门控与实测角速度分别记录，不把门控状态冒充传感器反馈。
        values['liftoff_attitude_ready'] = getattr(gait, 'liftoff_attitude_ready', True)
        values['body_roll_rate'] = getattr(gait, 'body_roll_rate', 0.)
        velocity = getattr(self.core, 'com_velocity', None)
        values['centroid_velocity'] = velocity.tolist() if velocity is not None else []
        values['recovering_support'] = getattr(gait, 'recovering_support', False)
        recovery = getattr(self.core, 'recovery_forces', None)
        values['recovery_force_reference'] = recovery.tolist() if recovery is not None else [0.]*4
        return values


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument('--bundle', type=Path, required=True)
    args = parser.parse_args(remove_ros_args()[1:])
    run_control_node(lambda: StairsNode(args.bundle))
