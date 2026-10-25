"""四足法向力的一维零空间约束校正；保留原力矩目标和不可行时的限幅。"""
import numpy as np

from go1_gazebo.kinematics import Vector


def feasible_shift(values: Vector, direction: Vector, limit: float) -> Vector | None:
    # 等式的零空间只有一维；求所有脚同时满足力上下限的参数区间。
    tolerance = np.finfo(float).eps*max(1., float(np.linalg.norm(direction)))
    moving = np.abs(direction) > tolerance
    if np.any((values[~moving] < 0.) | (values[~moving] > limit)):
        return None
    if not np.any(moving):
        return values.copy()
    first = -values[moving]/direction[moving]
    second = (limit-values[moving])/direction[moving]
    lower, upper = float(np.max(np.minimum(first, second))), float(np.min(np.maximum(first, second)))
    if lower > upper:
        return None
    # 原解为加权最小范数解，选择最接近零的校正即为同一代价下的约束最优解。
    return np.clip(values+float(np.clip(0., lower, upper))*direction, 0., limit)


def bounded_vertical_forces(arms: Vector, force: Vector, moment: Vector,
                            weights: Vector, limit: float) -> Vector:
    # 只修正原解不可行的四足状态；三足、双足及不可达目标继续保留原限幅。
    weights = np.asarray(weights, dtype=float)
    if (weights.shape != (len(arms),) or not np.all(np.isfinite(weights))
            or np.any(weights < 0.) or np.sum(weights) <= 0. or not np.isfinite(limit) or limit <= 0.):
        raise ValueError('承重权重与力上限无效')
    matrix = np.vstack([np.ones(len(arms)), arms[:, 1], -arms[:, 0]])
    z = float(np.average(arms[:, 2], weights=weights))
    rhs = np.array([force[2], moment[0]+z*force[1], moment[1]-z*force[0]])
    weighted = matrix*weights
    values = weights*np.linalg.lstsq(weighted, rhs, rcond=None)[0]
    if np.all((values >= 0.) & (values <= limit)):
        return values
    if len(arms) == 4 and np.all(weights > 0.):
        _, singular, right = np.linalg.svd(weighted, full_matrices=True)
        tolerance = np.finfo(float).eps*max(weighted.shape)*singular[0]
        if singular[-1] > tolerance:
            feasible = feasible_shift(values, weights*right[-1], limit)
            if feasible is not None:
                return feasible
    return np.clip(values, 0., limit)
