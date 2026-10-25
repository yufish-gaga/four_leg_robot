"""自动组合路线生命周期入口：同一机器人、同一套关节控制与保护服务。"""
import argparse
import hashlib
import json
from pathlib import Path
from typing import Any

from rclpy.utilities import remove_ros_args
from std_srvs.srv import SetBool

from go1_gazebo.combined_core import CombinedCore
from go1_gazebo.contact_feedback import contact_source
from go1_gazebo.combined_route import region
from go1_gazebo.locomotion_node import LocomotionNode
from go1_gazebo.model import official_robot
from go1_gazebo.slope_node import SlopeNode
from go1_gazebo.stairs_gait import StairsGait
from go1_gazebo.stairs_node import StairsNode
from go1_gazebo.standing_core import Feedback
from go1_gazebo.standing_node import run_control_node


class CombinedNode(StairsNode):
    def __init__(self, bundle: Path) -> None:
        LocomotionNode.__init__(self)
        data = json.loads((bundle/'manifest.json').read_text())
        if hashlib.sha256((bundle/'world.sdf').read_bytes()).hexdigest() != data['sdf_sha256']:
            raise ValueError('组合路线 manifest 与实际 SDF 指纹不一致')
        self.core = CombinedCore(official_robot(), self.names, self.tuning, data)
        self.collision_events: list[dict[str, Any]] = []
        for link in ['trunk']+[f'{leg}_{part}' for leg in self.cfg['legs'] for part in ('thigh', 'calf')]:
            message_type, topic = contact_source(self.cfg, f'collisions/{link}')
            self.create_subscription(message_type, topic,
                lambda message, key=link: self.on_collision(message, key), 1)

    def select_gait(self, request: SetBool.Request, response: SetBool.Response) -> SetBool.Response:
        # 自动任务拒绝手动改步态，切换只由已知路线和四足支撑门控触发。
        response.success, response.message = False, '组合路线自动管理步态，不接受手动切换'
        return response

    def telemetry_fields(self, state: Feedback) -> dict[str, Any]:
        values = SlopeNode.telemetry_fields(self, state)
        g = self.core.gait
        crawl = isinstance(g, StairsGait)
        values.update(com=self.core.com.tolist(), planner='stairs' if crawl else 'slope',
            stairs_stage=g.stage if crawl else 'rising' if g is None else 'trot', stairs_leg=g.leg if crawl else -1,
            support_margin=g.margin if crawl else 0., event_id=g.event_id if crawl else 0,
            # 起立、对角步态和台阶共用固定字段，完整保留两个接触计时。
            touchdown_stable=g.touchdown_stable if crawl else 0.,
            landing_stable=g.landing_stable if crawl else 0.,
            stair_event=json.dumps(g.event if crawl else {}), lifts=g.lift_count if crawl else 0,
            touchdowns=g.touchdown_count if crawl else 0, early_touchdowns=g.early_count if crawl else 0,
            collision_count=len(self.collision_events), collision_events=json.dumps(self.collision_events),
            route_stage=self.core.route.stage, route_events=json.dumps(self.core.route.events),
            handoffs=json.dumps(self.core.handoffs), effective_command=self.core.effective_command,
            terrain_region=region(self.core.terrain, float(state.position[0])),
            alignment_distance=self.core.alignment_distance, alignment_remaining=self.core.alignment_remaining,
            activation_count=self.core.activations, activation_stamp=self.core.started)
        # 记录恢复压力指令，接触反馈仍来自原传感器；不能把指令当实测承重。
        values['landing_blend_elapsed'] = getattr(g, 'landing_blend_elapsed', 0.)
        values['support_preview_fraction'] = getattr(g, 'support_preview_fraction', 0.)
        # 起脚姿态门控与实测角速度分别记录，不把门控状态冒充传感器反馈。
        values['liftoff_attitude_ready'] = getattr(g, 'liftoff_attitude_ready', True)
        values['body_roll_rate'] = getattr(g, 'body_roll_rate', 0.)
        velocity = getattr(self.core, 'com_velocity', None)
        values['centroid_velocity'] = velocity.tolist() if velocity is not None else []
        values['recovering_support'] = getattr(g, 'recovering_support', False)
        recovery = getattr(self.core, 'recovery_forces', None)
        values['recovery_force_reference'] = recovery.tolist() if recovery is not None else [0.]*4
        return values


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument('--bundle', type=Path, required=True)
    args = parser.parse_args(remove_ros_args()[1:])
    run_control_node(lambda: CombinedNode(args.bundle))
