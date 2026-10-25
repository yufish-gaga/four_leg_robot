"""已知直线坡面的姿态、足端高度和摩擦锥适应，不包含台阶规划。"""
import copy
from dataclasses import replace
import math
from pathlib import Path
from typing import Any
import xml.etree.ElementTree as ET

from ament_index_python.packages import get_package_share_directory
import numpy as np
import yaml

from go1_gazebo.gait import Gait
from go1_gazebo.kinematics import Vector
from go1_gazebo.locomotion_core import LocomotionCore, settings, vertical_forces
from go1_gazebo.standing_core import Feedback
from go1_gazebo.terrain_config import height


def settings_slope() -> tuple[dict[str, Any], dict[str, Any]]:
    tuning = yaml.safe_load((Path(get_package_share_directory('go1_gazebo'))/'config/slope.yaml').read_text())
    walking = copy.deepcopy(settings())
    for key, value in tuning['walking_overrides'].items():
        if isinstance(value, dict):
            walking[key].update(value)
        else:
            walking[key] = value
    for section in ('adaptation', 'test'):
        if any(not isinstance(v, (int, float)) or not math.isfinite(v) or v <= 0
               for v in tuning[section].values()):
            raise ValueError('斜坡适应及验收参数必须为正有限数值')
    if not 0 < tuning['adaptation']['friction_safety_factor'] <= 1:
        raise ValueError('摩擦安全系数必须位于 (0,1]')
    return walking, tuning


def gradient(data: dict[str, Any], x: float) -> float:
    for segment in reversed(data['segments']):
        if segment['x0'] <= x <= segment['x1']:
            return (segment['z1']-segment['z0'])/(segment['x1']-segment['x0'])
    raise ValueError('坡面查询超出已知地形')


def pitch_rotation(pitch: float) -> Vector:
    c, s = math.cos(pitch), math.sin(pitch)
    return np.array([[c, 0., s], [0., 1., 0.], [-s, 0., c]])


def friction_project(force: Vector, slope: float, mu: float, limit: float) -> Vector:
    # 世界系重力支撑投影到每足真实坡面锥；不把世界 z 误当成坡面法向。
    normal = np.array([-slope, 0., 1.])/math.sqrt(1+slope*slope)
    normal_force = float(np.clip(force@normal, 0., limit))
    tangent = force-(force@normal)*normal
    tangent *= min(1., mu*normal_force/max(float(np.linalg.norm(tangent)), 1e-10))
    return normal_force*normal+tangent


class SlopeGait(Gait):
    def __init__(self, cfg: dict[str, Any], feet: Vector, position: Vector,
                 heading: Vector, now: float, data: dict[str, Any]) -> None:
        super().__init__(cfg, feet, position, heading, now)
        self.data = data

    def landing(self, leg: int, position: Vector, speed: float, measured_speed: float) -> Vector:
        target = super().landing(leg, position, speed, measured_speed)
        # 实际体态逆解配套 Unitree FeetEndCal 的摆腿推进预测；平地基线的 Gait 不变。
        if self.kind == 'trot':
            target[:2] += self.heading[:2, 0]*measured_speed*self.cfg['trot']['period']*(1-self.cfg['trot']['duty_factor'])
        slope = gradient(self.data, float(target[0]))
        # contact_height 沿坡面法向定义，球心需要对应的竖直偏移。
        target[2] = height(self.data, float(target[0]))+self.cfg['contact_height']*math.sqrt(1+slope*slope)
        return target


class SlopeCore(LocomotionCore):
    def __init__(self, robot: ET.Element, names: list[str], cfg: dict[str, Any],
                 data: dict[str, Any]) -> None:
        walking, self.slope_tuning = settings_slope()
        super().__init__(robot, names, cfg, walking)
        if data['scene'] not in ('slope', 'flat'):
            raise ValueError('斜坡入口仅支持连续平地/坡面，不支持台阶')
        angle = data['config']['geometry']['slope_angle_deg'] if data['scene'] == 'slope' else 0.
        if angle > self.slope_tuning['adaptation']['maximum_slope_deg']:
            raise ValueError('输入坡度超过已配置的控制范围')
        self.terrain = data
        self.pitch_reference = self.pitch_velocity = self.vertical_velocity = 0.
        self.body_rotation = np.eye(3)
        self.foot_forces = np.zeros((4, 3))

    def start(self, state: Feedback, now: float) -> None:
        super().start(state, now)
        self.pitch_reference = self.pitch_velocity = self.vertical_velocity = 0.
        self.body_rotation = np.eye(3)

    def can_reset(self, state: Feedback) -> bool:
        # 本阶段不提供坡中再起立；避免复用平地起立目标把高处机器人压向世界 z=0。
        tolerance = self.slope_tuning['adaptation']['reset_ground_tolerance']
        return (all(abs(height(self.terrain, float(foot[0]))) <= tolerance for foot in self.world_feet(state))
                and super().can_reset(state))

    def safety(self, state: Feedback, now: float, age: float) -> None:
        relative = state.position.copy()
        relative[2] -= height(self.terrain, float(state.position[0]))
        # 只更换高度坐标，保留姿态、关节、反馈超时与接触丢失的全部原保护。
        super().safety(replace(state, position=relative), now, age)

    def initialize_gait(self, state: Feedback, now: float) -> None:
        super().initialize_gait(state, now)
        self.gait = SlopeGait(self.walking, self.world_feet(state), state.position,
                              self.heading, now, self.terrain)

    def motion_references(self, state: Feedback, now: float, dt: float) -> None:
        c = self.walking
        desired = self.commanded if now-self.command_stamp <= c['command_timeout'] else 0.
        self.speed += float(np.clip(desired-self.speed, -c['acceleration']*dt, c['acceleration']*dt))
        previous_x = float(self.path[0])
        self.path += self.heading@np.array([self.speed*dt, 0., 0.])
        # 参考 Unitree calcCmd 约束纵向参考误差；横向仍跟踪原直线路径。
        limit = self.slope_tuning['adaptation']['maximum_position_error']
        lead = float((self.path-state.position)@self.heading[:, 0])
        self.path += self.heading[:, 0]*(float(np.clip(lead, -limit, limit))-lead)
        self.surface_advance = height(self.terrain, float(self.path[0]))-height(self.terrain, previous_x)
        feet = self.gait.update(now, dt, self.speed, desired, state.position,
            float((self.heading.T@state.velocity)[0]), self.world_feet(state))
        self.anchor[:2] = self.path[:2]+(self.heading@np.r_[self.gait.shift, 0.])[:2]
        self.surface_reference(dt)
        # 摆腿使用实际体态，触地后在双支撑期恢复期望体态；支撑腿保留现有位置保持。
        self.set_targets(feet, np.r_[self.anchor[:2], self.height_reference], self.body_rotation,
                         dt, state, self.gait.ik_weights(now))

    def surface_reference(self, dt: float) -> None:
        c = self.walking
        # 前后髋处剖面高度差使进入/离开坡面连续过渡，不在接缝处瞬间跳变俯仰。
        xs = np.array([model.origin[0] for model in self.models])+self.path[0]
        zs = np.array([height(self.terrain, float(x)) for x in xs])
        grade = float(np.dot(xs-xs.mean(), zs-zs.mean())/np.sum((xs-xs.mean())**2))
        # 地形坡度可大于机身已验证的俯仰范围，保留姿态余量而不放宽验收门限。
        body_limit = math.radians(self.slope_tuning['adaptation']['maximum_body_pitch_deg'])
        wanted_pitch = float(np.clip(-math.atan(grade), -body_limit, body_limit))
        limit = self.slope_tuning['adaptation']['pitch_rate']*dt
        delta = float(np.clip(wanted_pitch-self.pitch_reference, -limit, limit))
        self.pitch_reference += delta
        self.pitch_velocity = delta/dt
        self.body_rotation = self.heading@pitch_rotation(self.pitch_reference)
        target_height = height(self.terrain, float(self.path[0]))+c['height']
        # 已知剖面按实际前进量做高度前馈；原 height_rate 仅限残余误差修正，不能钳住爬坡所需速度。
        advance = getattr(self, 'surface_advance', 0.)
        self.surface_advance = 0.
        dz = advance+float(np.clip(target_height-self.height_reference-advance,
                                  -c['height_rate']*dt, c['height_rate']*dt))
        self.height_reference += dz
        self.vertical_velocity = dz/dt

    def support_efforts(self, state: Feedback) -> Vector:
        if self.mode == 'protected':
            return np.zeros(12)
        if self.gait is None:
            return super().support_efforts(state)
        c = self.walking
        reference = np.r_[self.anchor[:2], self.height_reference]
        velocity = self.reference_velocity()
        force = np.asarray(c['body_kp'])*(reference-state.position)+np.asarray(c['body_kd'])*(velocity-state.velocity)
        force[2] += self.mass*self.cfg['gravity']
        error = sum((np.cross(state.rotation[:, i], self.body_rotation[:, i]) for i in range(3)))/2
        omega = state.rotation@state.omega-self.heading@np.array([0., self.pitch_velocity, 0.])
        moment = np.r_[c['attitude_kp'], c['yaw_kp']]*error-np.r_[c['attitude_kd'], c['yaw_kd']]*omega
        return self.distribute(state, force, moment)

    def reference_velocity(self) -> Vector:
        # 台阶规划可提供与位置参考一致的横移速度，坡面保持原参考。
        return self.heading@np.array([self.speed, 0., self.vertical_velocity])

    def normal_forces(self, arms: Vector, force: Vector, moment: Vector, weights: Vector) -> Vector:
        # 默认维持原分配，台阶可单独覆盖；平地和坡面不改变求解方法。
        return np.clip(vertical_forces(arms, force, moment, weights), 0., self.walking['maximum_foot_force'])

    def distribute(self, state: Feedback, force: Vector, moment: Vector,
                   load_weights: Vector | None = None) -> Vector:
        active = np.flatnonzero(~self.gait.active)
        feet = self.world_feet(state)
        arms = feet[active]-state.position
        c = self.walking
        weights = self.gait.load_weights()[active] if load_weights is None else load_weights[active]
        fz = self.normal_forces(arms, force, moment, weights)
        # 水平力和偏航力矩沿用相同承重相位，零权重足不分走虚拟机身力。
        offsets = arms[:, :2]-np.average(arms[:, :2], axis=0, weights=weights)
        yaw_forces = moment[2]*weights[:, None]*np.column_stack([-offsets[:, 1], offsets[:, 0]])/max(float(np.sum(weights[:, None]*offsets**2)), 1e-10)
        mu = min(c['friction_ratio'], self.terrain['config']['geometry']['friction']
                 *self.slope_tuning['adaptation']['friction_safety_factor'])
        self.foot_forces[:] = 0.
        efforts = np.zeros((4, 3))
        for index, normal, yaw_force, weight in zip(active, fz, yaw_forces, weights):
            requested = np.r_[force[:2]*weight/np.sum(weights)+yaw_force, normal]
            actual = friction_project(requested, gradient(self.terrain, float(feet[index, 0])), mu, c['maximum_foot_force'])
            self.foot_forces[index] = actual
            efforts[index] = -self.models[index].jacobian(state.q.reshape(4, 3)[index]).T@(state.rotation.T@actual)
        return efforts.ravel()
