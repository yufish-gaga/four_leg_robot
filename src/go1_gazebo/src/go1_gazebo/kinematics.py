"""官方 Go1 的解析单腿运动学；局部坐标轴与机身对齐，原点为髋关节原点。"""
from dataclasses import dataclass
import itertools
import math
import xml.etree.ElementTree as ET

import numpy as np
from numpy.typing import NDArray

Vector = NDArray[np.float64]
EPSILON = 1e-10  # 仅用于浮点几何容差，不截断不可达的机器人目标。


class UnreachableTarget(ValueError):
    """目标不在几何可达域内。"""


class JointLimitViolation(ValueError):
    """几何解存在，但不满足官方关节限位。"""


def vector(value: object) -> Vector:
    result = np.asarray(value, dtype=float)
    if result.shape != (3,) or not np.all(np.isfinite(result)):
        raise ValueError('运动学输入必须为三个有限数值')
    return result


def equivalents(angle: float, limits: Vector) -> list[float]:
    # 保留官方有界关节区间内的 2π 等价解，防止 atan2 跨分支引起跳变。
    return [float(np.clip(angle + turn * 2 * math.pi, *limits))
            for turn in (-1, 0, 1)
            if limits[0] - EPSILON <= angle + turn * 2 * math.pi <= limits[1] + EPSILON]


@dataclass(frozen=True)
class LegKinematics:
    names: tuple[str, str, str]
    origin: Vector
    lateral: float
    upper_length: float
    lower_length: float
    limits: Vector
    velocity_limits: Vector

    @classmethod
    def from_urdf(cls, robot: ET.Element, leg: str) -> 'LegKinematics':
        names = tuple(f'{leg}_{part}_joint' for part in ('hip', 'thigh', 'calf'))
        joints = [robot.find(f"joint[@name='{name}']") for name in names]
        foot = robot.find(f"joint[@name='{leg}_foot_fixed']")
        if any(joint is None for joint in joints) or foot is None:
            raise ValueError(f'未知腿或缺失关节：{leg}')
        offsets = [np.fromstring(j.find('origin').get('xyz'), sep=' ') for j in joints + [foot]]
        for joint, axis in zip(joints, np.eye(3)[[0, 1, 1]]):
            if not np.allclose(np.fromstring(joint.find('axis').get('xyz'), sep=' '), axis):
                raise ValueError('解析模型仅支持 Go1 的 X-Y-Y 关节轴')
        if any(not np.allclose(np.fromstring(j.find('origin').get('rpy', '0 0 0'), sep=' '), 0) for j in joints + [foot]):
            raise ValueError('解析模型不支持带额外旋转的关节原点')
        if not np.allclose(offsets[1][[0, 2]], 0) or any(not np.allclose(p[:2], 0) or p[2] >= 0 for p in offsets[2:]):
            raise ValueError('解析模型的连杆几何与官方 Go1 不一致')
        limits = np.array([[float(j.find('limit').get(k)) for k in ('lower', 'upper')] for j in joints])
        speeds = np.array([float(j.find('limit').get('velocity')) for j in joints])
        return cls(names, offsets[0], float(offsets[1][1]), -float(offsets[2][2]),
                   -float(offsets[3][2]), limits, speeds)

    def forward(self, angles: object) -> Vector:
        a, b, c = vector(angles)
        x = -self.upper_length * math.sin(b) - self.lower_length * math.sin(b + c)
        z = -self.upper_length * math.cos(b) - self.lower_length * math.cos(b + c)
        return np.array([x, self.lateral * math.cos(a) - z * math.sin(a),
                         self.lateral * math.sin(a) + z * math.cos(a)])

    def inverse(self, point: object, seed: object) -> Vector:
        x, y, z = vector(point)
        reference = vector(seed)
        if np.any(reference < self.limits[:, 0]) or np.any(reference > self.limits[:, 1]):
            raise JointLimitViolation('分支参考角超出关节限位')
        squared = y*y + z*z - self.lateral*self.lateral
        if squared < -EPSILON:
            raise UnreachableTarget('目标进入髋部横向偏移形成的不可达圆柱')
        cosine = (x*x + squared - self.upper_length**2 - self.lower_length**2) / (2*self.upper_length*self.lower_length)
        if abs(cosine) > 1 + EPSILON:
            raise UnreachableTarget('目标超出两段连杆的几何可达范围')
        candidates = self._candidates(x, y, z, math.sqrt(max(0, squared)),
                                      math.acos(float(np.clip(cosine, -1, 1))))
        if not candidates:
            raise JointLimitViolation('目标的所有解析分支均超出官方关节限位')
        return min(candidates, key=lambda q: float(np.linalg.norm(q - reference)))

    def _candidates(self, x: float, y: float, z: float, radius: float,
                    knee_magnitude: float) -> list[Vector]:
        results = []
        for sagittal_z, knee in itertools.product((-radius, radius), (-knee_magnitude, knee_magnitude)):
            hip = math.atan2(z, y) - math.atan2(sagittal_z, self.lateral)
            thigh = math.atan2(-x, -sagittal_z) - math.atan2(
                self.lower_length*math.sin(knee), self.upper_length+self.lower_length*math.cos(knee))
            options = [equivalents(q, bounds) for q, bounds in zip((hip, thigh, knee), self.limits)]
            results.extend(np.array(q) for q in itertools.product(*options))
        return results

    def jacobian(self, angles: object) -> Vector:
        a, b, c = vector(angles)
        x, y, z = self.forward(angles)
        w = -self.upper_length*math.cos(b) - self.lower_length*math.cos(b+c)
        knee_z = self.lower_length*math.sin(b+c)
        return np.array([[0, w, -self.lower_length*math.cos(b+c)],
                         [-z, x*math.sin(a), -knee_z*math.sin(a)],
                         [y, -x*math.cos(a), knee_z*math.cos(a)]])

    def derivatives(self, angles: Vector, velocity: Vector, acceleration: Vector,
                    maximum_condition: float) -> tuple[Vector, Vector]:
        jacobian = self.jacobian(angles)
        if np.linalg.cond(jacobian) > maximum_condition:
            raise UnreachableTarget('目标过于接近运动学奇异位置')
        speed = np.linalg.solve(jacobian, vector(velocity))
        # 中心差分仅计算 J 的方向导数，不用迭代优化替代解析逆解。
        step = math.sqrt(np.finfo(float).eps)
        change = (self.jacobian(angles + step*speed) - self.jacobian(angles - step*speed)) / (2*step)
        accel = np.linalg.solve(jacobian, vector(acceleration) - change @ speed)
        return speed, accel
