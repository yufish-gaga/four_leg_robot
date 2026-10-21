"""平地站立的纯计算核心：五次插值、虚拟机身力、关节 PD 与锁存保护。"""
from dataclasses import dataclass
from pathlib import Path
from typing import Any
import xml.etree.ElementTree as ET

from ament_index_python.packages import get_package_share_directory
import numpy as np
import yaml

from go1_gazebo.kinematics import LegKinematics, Vector


def settings() -> dict[str, Any]:
    folder = Path(get_package_share_directory('go1_gazebo')) / 'config'
    cfg = yaml.safe_load((folder/'standing.yaml').read_text())
    native = yaml.safe_load((folder/'effort_controllers.yaml').read_text())['/**/joint_effort_controller']['ros__parameters']
    # 同一份原生 PD 参数供目标生成、验收和控制插件读取，避免多处调参不一致。
    cfg.update({name: native[name] for name in ('effort_limits', 'effort_slew', 'protection_damping', 'protection_effort')})
    cfg.update(joint_kp=native['kp'], joint_kd=native['kd'])
    return cfg


def rotation(quaternion: object) -> Vector:
    q = np.asarray(quaternion, dtype=float)
    if q.shape != (4,) or not np.all(np.isfinite(q)) or np.linalg.norm(q) < 1e-10:
        raise ValueError('反馈四元数无效')
    x, y, z, w = q / np.linalg.norm(q)
    return np.array([[1-2*(y*y+z*z), 2*(x*y-z*w), 2*(x*z+y*w)],
                     [2*(x*y+z*w), 1-2*(x*x+z*z), 2*(y*z-x*w)],
                     [2*(x*z-y*w), 2*(y*z+x*w), 1-2*(x*x+y*y)]])


@dataclass
class Feedback:
    q: Vector
    dq: Vector
    position: Vector
    velocity: Vector
    rotation: Vector
    omega: Vector
    contacts: Vector

    @property
    def angles(self) -> Vector:
        r = self.rotation
        return np.array([np.arctan2(r[2, 1], r[2, 2]),
                         np.arcsin(np.clip(-r[2, 0], -1, 1))])

    @property
    def tilt(self) -> float:
        return float(np.arccos(np.clip(self.rotation[2, 2], -1, 1)))

    def validate(self) -> None:
        shapes = [(12,), (12,), (3,), (3,), (3, 3), (3,), (4,)]
        for value, shape in zip(vars(self).values(), shapes):
            if value.shape != shape or not np.all(np.isfinite(value)):
                raise ValueError('站立反馈缺项、维度错误或含非有限数值')


class StandingCore:
    def __init__(self, robot: ET.Element, names: list[str], cfg: dict[str, Any]) -> None:
        self.cfg, self.names = cfg, names
        self.models = [LegKinematics.from_urdf(robot, name.split('_')[0]) for name in names[::3]]
        self.mass = sum(float(m.get('value')) for m in robot.findall('link/inertial/mass'))
        self.limits = np.vstack([m.limits for m in self.models])
        official = np.array([float(robot.find(f"joint[@name='{n}']/limit").get('effort')) for n in names])
        self.effort_limits = np.minimum(np.tile(cfg['effort_limits'], 4), official)
        self.kp, self.kd = np.tile(cfg['joint_kp'], 4), np.tile(cfg['joint_kd'], 4)
        self.nominal = self._nominal(robot)
        self.mode, self.reason = 'waiting', ''
        self.started = self.last_time = self.contact_lost = 0.0
        self.initial = self.target = self.nominal.copy()
        self.anchor = np.zeros(3)
        self.height_reference = float(cfg['height'])

    def _nominal(self, robot: ET.Element) -> Vector:
        result = []
        for model in self.models:
            radius = float(robot.find(f"link[@name='{model.names[0][:2]}_foot']/collision/geometry/sphere").get('radius'))
            point = [self.cfg['foot_x'], model.lateral, radius-self.cfg['height']]
            # 使用阶段 3 的解析 IK，限位留出余量并固定膝盖分支。
            seed = np.mean(model.limits, axis=1)
            result.extend(model.inverse(point, seed))
        result = np.asarray(result)
        if np.any(result < self.limits[:, 0]+self.cfg['joint_margin']) or np.any(result > self.limits[:, 1]-self.cfg['joint_margin']):
            raise ValueError('站立高度生成的关节目标接近限位')
        return result

    def start(self, state: Feedback, now: float) -> None:
        state.validate()
        self.initial, self.target = state.q.copy(), state.q.copy()
        self.anchor = state.position.copy()
        self.started = self.last_time = self.contact_lost = now
        self.mode, self.reason = 'rising', ''

    def protect(self, reason: str) -> None:
        self.mode, self.reason = 'protected', reason

    def can_reset(self, state: Feedback) -> bool:
        state.validate()
        c = self.cfg
        return (state.tilt < c['reset_tilt'] and state.position[2] > c['reset_height']
                and np.linalg.norm(state.velocity) < c['reset_speed']
                and np.count_nonzero(state.contacts) >= c['reset_contacts'])

    def safety(self, state: Feedback, now: float, age: float) -> None:
        c = self.cfg
        if age > c['sensor_timeout'] or age < 0:
            self.protect('stale_feedback')
        elif state.tilt > c['fall_tilt']:
            self.protect('fall_tilt')
        if self.mode == 'protected':
            return
        # 力矩控制器加载前允许正常蹲伏；只有起立阶段使用更低的腹部离地阈值。
        minimum = c['startup_height'] if self.mode == 'rising' else c['fall_height']
        if self.mode != 'protected' and (state.position[2] < minimum or state.position[2] > c['maximum_height']):
            self.protect('fall_height')
        elif np.max(np.abs(state.dq)) > c['maximum_joint_speed']:
            self.protect('joint_overspeed')
        elif np.any(state.q < self.limits[:, 0]-c['joint_margin']) or np.any(state.q > self.limits[:, 1]+c['joint_margin']):
            self.protect('joint_limit')
        if np.count_nonzero(state.contacts) >= c['minimum_contacts']:
            self.contact_lost = now
        elif now-self.contact_lost > c['contact_loss_seconds']:
            self.protect('contact_loss')

    def references(self, now: float, dt: float) -> None:
        c = self.cfg
        phase = float(np.clip((now-self.started)/c['rise_seconds'], 0, 1))
        blend = 10*phase**3-15*phase**4+6*phase**5
        desired = self.initial+blend*(self.nominal-self.initial)
        # 每次目标均同时满足官方位置限位和配置的变化率上限。
        delta = np.clip(desired-self.target, -c['joint_target_speed']*dt, c['joint_target_speed']*dt)
        # 当前姿态可能贴近限位，逐步退回安全目标，不先跳到余量边界。
        self.target = np.clip(self.target+delta, self.limits[:, 0], self.limits[:, 1])
        self.height_reference = self.anchor[2]+blend*(c['height']-self.anchor[2])
        if phase >= 1:
            self.mode = 'standing'

    def support_efforts(self, state: Feedback) -> Vector:
        c = self.cfg
        reference = np.array([*self.anchor[:2], self.height_reference])
        force = np.asarray(c['body_kp'])*(reference-state.position)-np.asarray(c['body_kd'])*state.velocity
        force[2] += self.mass*c['gravity']
        moment = -np.asarray(c['attitude_kp'])*state.angles-np.asarray(c['attitude_kd'])*state.omega[:2]
        feet = np.array([m.origin+m.forward(q) for m, q in zip(self.models, state.q.reshape(4, 3))])
        arms = feet @ state.rotation.T
        # 平地近水平四足分配；不把接触消息中的空力字段解释为实测足力。
        vertical = force[2]/4 + arms[:, 1]*moment[0]/np.sum(arms[:, 1]**2)-arms[:, 0]*moment[1]/np.sum(arms[:, 0]**2)
        output = []
        for model, q, fz in zip(self.models, state.q.reshape(4, 3), vertical):
            fz = float(np.clip(fz, 0, c['maximum_foot_force']))
            horizontal = force[:2]/4
            scale = min(1.0, c['friction_ratio']*fz/max(float(np.linalg.norm(horizontal)), 1e-10))
            local_force = state.rotation.T @ np.array([*(horizontal*scale), fz])
            output.extend(-model.jacobian(q).T @ local_force)
        return np.asarray(output)

    def step(self, state: Feedback, now: float, age: float) -> Vector:
        state.validate()
        dt = now-self.last_time
        if not np.isfinite(now) or not np.isfinite(age):
            raise ValueError('控制时间必须有限')
        if dt <= 0 or dt > self.cfg['maximum_control_gap']:
            self.protect('clock_jump_or_control_gap')
        dt = float(np.clip(dt, 0, self.cfg['maximum_control_gap']))
        self.last_time = now
        if self.mode != 'protected':
            self.safety(state, now, age)
        if self.mode == 'protected':
            return np.zeros(12)
        self.references(now, dt)
        # 只生成前馈；PD、最终力矩/变化率限幅和失联阻尼由 1 kHz 插件执行。
        return self.support_efforts(state)
