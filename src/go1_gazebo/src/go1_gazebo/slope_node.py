"""阶段七生命周期入口；复用纵向速度、步态选择、遥测与保护接口。"""
import argparse
import hashlib
import json
from pathlib import Path
from typing import Any

from rclpy.utilities import remove_ros_args

from go1_gazebo.locomotion_node import LocomotionNode
from go1_gazebo.model import official_robot
from go1_gazebo.slope_core import SlopeCore
from go1_gazebo.standing_core import Feedback
from go1_gazebo.standing_node import run_control_node
from go1_gazebo.terrain_config import height


class SlopeNode(LocomotionNode):
    def __init__(self, bundle: Path) -> None:
        super().__init__()
        data = json.loads((bundle/'manifest.json').read_text())
        if hashlib.sha256((bundle/'world.sdf').read_bytes()).hexdigest() != data['sdf_sha256']:
            raise ValueError('已知坡面与实际 SDF 指纹不一致')
        # 只替换计算核心，不新增第二套速度订阅或关节 PD。
        self.core = SlopeCore(official_robot(), self.names, self.tuning, data)

    def telemetry_fields(self, state: Feedback) -> dict[str, Any]:
        values = super().telemetry_fields(state)
        values.update(pitch_reference=self.core.pitch_reference,
            ground_height=height(self.core.terrain, float(state.position[0])),
            body_reference=[*self.core.anchor[:2], self.core.height_reference],
            # 这是规划前馈而非测得足力；保护时该参考已禁用。
            support_force_reference=self.core.foot_forces.tolist() if self.core.mode != 'protected' else [[0.]*3 for _ in range(4)],
            vertical_reference_velocity=self.core.vertical_velocity,
            terrain_scene=self.core.terrain['scene'])
        return values


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument('--bundle', type=Path, required=True)
    args = parser.parse_args(remove_ros_args()[1:])
    run_control_node(lambda: SlopeNode(args.bundle))
