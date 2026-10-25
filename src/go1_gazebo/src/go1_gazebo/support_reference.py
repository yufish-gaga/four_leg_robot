"""接触恢复期间只依赖实测有效支撑区，不沿用缺失支撑脚构成的目标。"""
from typing import Any

import numpy as np

from go1_gazebo.kinematics import Vector
from go1_gazebo.gait import smooth
from go1_gazebo.stairs_geometry import continuous_support_target


def contact_reference(normal: Vector, shift: Vector, path: Vector, feet: Vector,
                      contacts: Vector, active: Vector, heading: Vector,
                      planning: dict[str, Any]) -> tuple[Vector, bool]:
    # 摆动脚本就不要求接地；缺失的是计划支撑脚时才进入恢复参考。
    required = ~active
    measured = np.asarray(contacts, dtype=bool) & required
    if np.all(measured[required]):
        return normal, False
    if np.count_nonzero(measured) < 3:
        # 两足不能定义静态支撑多边形，先制动重心参考，接触保护与恢复力继续独立工作。
        return shift.copy(), True
    target = continuous_support_target(path[:2], feet[measured, :2], heading, 0.,
        planning['target_margin'], planning['maximum_lateral_shift'])
    return target-path[:2], True


def support_preview(path: Vector, feet: Vector, heading: Vector, legs: tuple[int, int],
                    distances: tuple[float, float], elapsed: float,
                    planning: dict[str, Any]) -> tuple[Vector, float]:
    # 四足稳定着地期间连接当前与下一支撑目标；安全门控仍检查真实三足支撑。
    start = planning['landing_stable_seconds']
    width = max(planning['landing_blend_seconds']-start, 1e-10)
    fraction = smooth((elapsed-start)/width)
    targets = [continuous_support_target(path[:2], np.delete(feet[:, :2], leg, axis=0),
        heading, distance, planning['target_margin'], planning['maximum_lateral_shift'])
        for leg, distance in zip(legs, distances)]
    target = targets[0]+fraction*(targets[1]-targets[0])
    return target-path[:2], fraction
