"""仅补偿支撑足被机身位姿误差向上带离踏面的竖直参考。"""
import numpy as np

from go1_gazebo.kinematics import Vector
from go1_gazebo.standing_core import Feedback


def grounded_stance(feet: Vector, body: Vector, rotation: Vector, state: Feedback,
                    actual_weights: Vector, gain: float, limit: float) -> Vector:
    # 只抵消姿态误差带来的收脚，公共高度误差留给原支撑 IK 负反馈，避免机身漂高。
    transform = state.rotation@rotation.T
    predicted = state.position+(feet-body)@transform.T
    height_error = state.position[2]-body[2]
    excess = (predicted[:, 2]-feet[:, 2]-height_error)/transform[2, 2]
    correction = gain*(1.-actual_weights)*np.clip(excess, 0., limit)
    result = feet.copy()
    result[:, 2] -= correction
    return result
