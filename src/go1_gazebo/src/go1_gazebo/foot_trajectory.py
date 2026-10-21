"""五次多项式分段足端闭合轨迹，段间位置、速度和加速度连续。"""
from dataclasses import dataclass
from typing import Any

import numpy as np
from numpy.typing import NDArray

from go1_gazebo.kinematics import LegKinematics, Vector, vector


@dataclass(frozen=True)
class FootTrajectory:
    waypoints: NDArray[np.float64]
    durations: Vector
    cycles: int

    def __post_init__(self) -> None:
        if self.waypoints.ndim != 2 or self.waypoints.shape[1] != 3:
            raise ValueError('轨迹路点必须为 N×3')
        if len(self.waypoints) != len(self.durations) + 1 or not np.all(np.isfinite(self.waypoints)):
            raise ValueError('路点与分段数不匹配或包含非有限数值')
        if not np.all(np.isfinite(self.durations)) or np.any(self.durations <= 0):
            raise ValueError('轨迹每段时长必须为正有限数值')
        if isinstance(self.cycles, bool) or not isinstance(self.cycles, int) or self.cycles <= 0:
            raise ValueError('循环次数必须为正整数')
        if not np.array_equal(self.waypoints[0], self.waypoints[-1]):
            raise ValueError('测试轨迹必须闭合')

    @property
    def duration(self) -> float:
        return float(np.sum(self.durations) * self.cycles)

    def evaluate(self, time: float) -> tuple[Vector, Vector, Vector]:
        if not np.isfinite(time) or time < 0 or time > self.duration + 1e-10:
            raise ValueError('轨迹时间超出有效区间')
        if time >= self.duration:
            return self.waypoints[-1].copy(), np.zeros(3), np.zeros(3)
        local = time % float(np.sum(self.durations))
        edges = np.cumsum(self.durations)
        index = min(int(np.searchsorted(edges, local, side='right')), len(edges)-1)
        start = 0.0 if index == 0 else edges[index-1]
        duration = self.durations[index]
        s = (local-start) / duration
        blend = 10*s**3 - 15*s**4 + 6*s**5
        speed = (30*s**2 - 60*s**3 + 30*s**4) / duration
        accel = (60*s - 180*s**2 + 120*s**3) / duration**2
        delta = self.waypoints[index+1]-self.waypoints[index]
        return self.waypoints[index] + blend*delta, speed*delta, accel*delta

    @classmethod
    def for_leg(cls, model: LegKinematics, initial: object,
                cfg: dict[str, Any]) -> 'FootTrajectory':
        # 横向偏移按 URDF 的左右侧符号镜像，关节电机角保持官方定义。
        if cfg['lift_height'] <= 0 or cfg['stride'] <= 0 or cfg['lateral_shift'] < 0:
            raise ValueError('抬脚高度和前摆长度必须为正，横向幅值不得为负')
        home = model.forward(initial)
        lift = np.array([0.0, 0.0, cfg['lift_height']])
        swing = np.array([cfg['stride'], np.copysign(cfg['lateral_shift'], model.lateral), 0.0])
        points = np.array([home, home+lift, home+lift+swing, home+swing, home])
        return cls(points, np.asarray(cfg['phase_seconds'], dtype=float), cfg['cycles'])


@dataclass(frozen=True)
class JointPlan:
    times: Vector
    positions: Vector
    velocities: Vector
    accelerations: Vector


def plan_leg(model: LegKinematics, trajectory: FootTrajectory, seed: object,
             cfg: dict[str, Any]) -> JointPlan:
    # 整条轨迹在发送前完成可达性、限位、速度和分支连续性检查。
    interval = float(cfg['sample_period'])
    if not np.isfinite(interval) or interval <= 0:
        raise ValueError('轨迹采样间隔必须为正有限数值')
    times = np.unique(np.round(np.concatenate([
        np.linspace(0, trajectory.duration, int(np.ceil(trajectory.duration/interval))+1),
        np.concatenate([np.cumsum(trajectory.durations) + i*np.sum(trajectory.durations)
                        for i in range(trajectory.cycles)]), [0.0]]), 9))
    angles = vector(seed)
    positions, velocities, accelerations = [], [], []
    for time in times:
        point, speed, accel = trajectory.evaluate(float(time))
        angles = model.inverse(point, angles)
        joint_speed, joint_accel = model.derivatives(angles, speed, accel, cfg['maximum_jacobian_condition'])
        if np.any(np.abs(joint_speed) > model.velocity_limits):
            raise ValueError('足端轨迹需要的关节速度超过官方限制')
        positions.append(angles)
        velocities.append(joint_speed)
        accelerations.append(joint_accel)
    positions = np.array(positions)
    if np.max(np.abs(np.diff(positions, axis=0))) > cfg['maximum_joint_step']:
        raise ValueError('逆解分支或离散采样存在关节跳变')
    return JointPlan(times, positions, np.array(velocities), np.array(accelerations))
