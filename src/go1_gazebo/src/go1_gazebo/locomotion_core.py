"""平地步态闭环：复用站立保护，按支撑集合分配机身虚拟力。"""
from pathlib import Path
from typing import Any
import xml.etree.ElementTree as ET

from ament_index_python.packages import get_package_share_directory
import numpy as np
import yaml

from go1_gazebo.gait import Gait
from go1_gazebo.kinematics import Vector
from go1_gazebo.standing_core import Feedback, StandingCore


def settings() -> dict[str, Any]:
    path = Path(get_package_share_directory('go1_gazebo'))/'config/locomotion.yaml'
    cfg = yaml.safe_load(path.read_text())
    validate_settings(cfg)
    return cfg


def validate_settings(cfg: dict[str, Any]) -> None:
    # 在启动边界拒绝零周期、相位重叠及非有限参数，避免定时回调中才出现除零。
    positive = ['height', 'height_rate', 'maximum_velocity', 'acceleration', 'command_timeout',
                'velocity_epsilon', 'gait_switch_speed', 'lift_height', 'contact_height',
                'joint_target_speed', 'joint_velocity_filter', 'maximum_foot_force', 'friction_ratio']
    if any(not np.isfinite(cfg[key]) or cfg[key] <= 0 for key in positive):
        raise ValueError('步态周期、速率及尺寸必须为正有限数值')
    for key, size in [('body_kp', 3), ('body_kd', 3), ('attitude_kp', 2), ('attitude_kd', 2)]:
        values = np.asarray(cfg[key])
        if values.shape != (size,) or not np.all(np.isfinite(values)) or np.any(values < 0):
            raise ValueError(f'反馈参数无效：{key}')
    c, t = cfg['crawl'], cfg['trot']
    if not 0.5 < t['duty_factor'] < 1 or not np.isfinite(t['period']) or t['period'] <= 0:
        raise ValueError('对角步态需正周期和 0.5～1 的占空比')
    if t['offsets'] != [0., .5, .5, 0.] or sorted(c['order']) != list(range(4)):
        raise ValueError('步态腿序或对角相位映射无效')
    if not 0 < c['transfer_seconds'] < c['step_seconds']-c['swing_seconds'] or c['swing_seconds'] <= 0:
        raise ValueError('爬行重心转移和摆动阶段时长无效')


def vertical_forces(arms: Vector, force: Vector, moment: Vector, weights: Vector | None = None) -> Vector:
    # 平地支撑集合求最小二乘，保留非负法向力；对角双支撑不伪称六维全可控。
    matrix = np.vstack([np.ones(len(arms)), arms[:, 1], -arms[:, 0]])
    weights = np.ones(len(arms)) if weights is None else np.asarray(weights)
    if (weights.shape != (len(arms),) or not np.all(np.isfinite(weights))
            or np.any(weights < 0) or np.sum(weights) <= 0):
        raise ValueError('承重权重必须有限非负且至少一足承重')
    z = float(np.average(arms[:, 2], weights=weights))
    rhs = np.array([force[2], moment[0]+z*force[1], moment[1]-z*force[0]])
    # 新触地足从零权重渐进接管，先在加权空间求解再恢复真实法向力。
    return np.maximum(weights*np.linalg.lstsq(matrix*weights, rhs, rcond=None)[0], 0.)


class LocomotionCore(StandingCore):
    def __init__(self, robot: ET.Element, names: list[str], cfg: dict[str, Any],
                 walking: dict[str, Any]) -> None:
        super().__init__(robot, names, cfg)
        validate_settings(walking)
        self.walking = walking
        self.gait: Gait | None = None
        self.feedback_state: Feedback | None = None
        self.commanded = self.speed = self.command_stamp = 0.0
        self.heading = np.eye(3)
        self.path = np.zeros(3)
        self.yaw = 0.0
        self.target_velocity = np.zeros(12)

    def start(self, state: Feedback, now: float) -> None:
        super().start(state, now)
        self.gait = None
        self.commanded = self.speed = 0.0
        self.command_stamp = now
        self.target_velocity[:] = 0.0

    def receive(self, values: list[float], now: float) -> None:
        # 本阶段仅接受纵向 Twist，其他分量拒绝，不能默默忽略运动意图。
        if len(values) != 6 or not np.all(np.isfinite(values)) or not np.isfinite(now):
            raise ValueError('cmd_vel 必须包含六个有限数值')
        if any(value != 0 for value in values[1:]):
            raise ValueError('阶段 5 仅支持 linear.x，其他 Twist 分量须为零')
        self.commanded = float(np.clip(values[0], -self.walking['maximum_velocity'], self.walking['maximum_velocity']))
        self.command_stamp = now

    def world_feet(self, state: Feedback) -> Vector:
        body = np.array([m.origin+m.forward(q) for m, q in zip(self.models, state.q.reshape(4, 3))])
        return state.position+body@state.rotation.T

    def initialize_gait(self, state: Feedback, now: float) -> None:
        self.yaw = float(np.arctan2(state.rotation[1, 0], state.rotation[0, 0]))
        c, s = np.cos(self.yaw), np.sin(self.yaw)
        self.heading = np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]])
        self.path = state.position.copy()
        self.gait = Gait(self.walking, self.world_feet(state), state.position, self.heading, now)

    def step(self, state: Feedback, now: float, age: float) -> Vector:
        self.feedback_state = state
        return super().step(state, now, age)

    def references(self, now: float, dt: float) -> None:
        state = self.feedback_state
        if self.mode != 'standing':
            super().references(now, dt)
            return
        if self.gait is None:
            self.initialize_gait(state, now)
        try:
            self.motion_references(state, now, dt)
        except ValueError as exc:
            self.protect(f'gait_planning: {exc}')
            self.target_velocity[:] = 0.0

    def motion_references(self, state: Feedback, now: float, dt: float) -> None:
        c = self.walking
        desired = self.commanded if now-self.command_stamp <= c['command_timeout'] else 0.0
        self.speed += float(np.clip(desired-self.speed, -c['acceleration']*dt, c['acceleration']*dt))
        self.path += self.heading@np.array([self.speed*dt, 0., 0.])
        measured_speed = float((self.heading.T@state.velocity)[0])
        feet = self.gait.update(now, dt, self.speed, desired, state.position,
                                measured_speed, self.world_feet(state))
        self.anchor[:2] = self.path[:2]+(self.heading@np.r_[self.gait.shift, 0.])[:2]
        self.height_reference += float(np.clip(c['height']-self.height_reference,
                                              -c['height_rate']*dt, c['height_rate']*dt))
        # 平地与斜坡共用 IK、目标限位和速度滤波，只由调用者提供参考机身变换。
        self.set_targets(feet, np.r_[self.anchor[:2], self.height_reference], self.heading, dt)

    def set_targets(self, feet: Vector, reference_body: Vector,
                    reference_rotation: Vector, dt: float,
                    swing_feedback: Feedback | None = None,
                    feedback_weights: Vector | None = None) -> None:
        c = self.walking
        desired_angles = []
        for leg, (model, foot, seed) in enumerate(zip(self.models, feet, self.target.reshape(4, 3))):
            # 默认使用连续期望机身；实际体态调用者用显式权重选择逆解坐标系。
            local = reference_rotation.T@(foot-reference_body)-model.origin
            weight = (0. if swing_feedback is None else float(self.gait.active[leg])
                      if feedback_weights is None else float(feedback_weights[leg]))
            actual_angles = None
            if weight > 0.:
                # 参考 Unitree calcQQd；纯实际机身逆解不应先求一个不会使用的期望机身解。
                actual = swing_feedback.rotation.T@(foot-swing_feedback.position)-model.origin
                actual_angles = model.inverse(actual, seed)
            angles = actual_angles if weight >= 1. else model.inverse(local, seed)
            if 0. < weight < 1.:
                angles = (1.-weight)*angles+weight*actual_angles
            desired_angles.extend(angles)
        desired_angles = np.asarray(desired_angles)
        delta = np.clip(desired_angles-self.target, -c['joint_target_speed']*dt, c['joint_target_speed']*dt)
        self.target += delta
        self.target = np.clip(self.target, self.limits[:, 0]+self.cfg['joint_margin'], self.limits[:, 1]-self.cfg['joint_margin'])
        alpha = dt/(c['joint_velocity_filter']+dt)
        self.target_velocity += alpha*(delta/dt-self.target_velocity)

    def support_efforts(self, state: Feedback) -> Vector:
        if self.mode == 'protected':
            return np.zeros(12)
        if self.gait is None:
            return super().support_efforts(state)
        c = self.walking
        reference = np.r_[self.anchor[:2], self.height_reference]
        velocity = self.heading@np.array([self.speed, 0., 0.])
        force = np.asarray(c['body_kp'])*(reference-state.position)+np.asarray(c['body_kd'])*(velocity-state.velocity)
        force[2] += self.mass*self.cfg['gravity']
        moment = np.r_[-np.asarray(c['attitude_kp'])*state.angles-np.asarray(c['attitude_kd'])*state.omega[:2], 0.]
        yaw = float(np.arctan2(state.rotation[1, 0], state.rotation[0, 0]))
        moment[2] = -c['yaw_kp']*np.arctan2(np.sin(yaw-self.yaw), np.cos(yaw-self.yaw))-c['yaw_kd']*state.omega[2]
        active = np.flatnonzero(~self.gait.active)
        arms = self.world_feet(state)[active]-state.position
        fz = np.clip(vertical_forces(arms, force, moment), 0, c['maximum_foot_force'])
        offsets = arms[:, :2]-np.mean(arms[:, :2], axis=0)
        yaw_forces = moment[2]*np.column_stack([-offsets[:, 1], offsets[:, 0]])/max(float(np.sum(offsets**2)), 1e-10)
        efforts = np.zeros((4, 3))
        for index, normal, yaw_force in zip(active, fz, yaw_forces):
            horizontal = force[:2]/len(active)+yaw_force
            horizontal *= min(1., c['friction_ratio']*normal/max(float(np.linalg.norm(horizontal)), 1e-10))
            local = state.rotation.T@np.r_[horizontal, normal]
            efforts[index] = -self.models[index].jacobian(state.q.reshape(4, 3)[index]).T@local
        return efforts.ravel()
