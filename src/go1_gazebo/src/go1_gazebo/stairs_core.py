"""已知连续台阶的重心约束爬行；原生 PD 和通用保护保持共用。"""
import copy
from pathlib import Path
from typing import Any
import xml.etree.ElementTree as ET

from ament_index_python.packages import get_package_share_directory
import numpy as np
import yaml

from go1_gazebo.locomotion_core import LocomotionCore, settings, validate_settings
from go1_gazebo.gait import smooth
from go1_gazebo.slope_core import SlopeCore, pitch_rotation
from go1_gazebo.stairs_gait import StairsGait
from go1_gazebo.stairs_geometry import MassModel, support_target
from go1_gazebo.standing_core import Feedback


def settings_stairs() -> tuple[dict[str, Any], dict[str, Any]]:
    tuning = yaml.safe_load((Path(get_package_share_directory('go1_gazebo'))/'config/stairs.yaml').read_text())
    walking = copy.deepcopy(settings())
    for key, value in tuning['walking_overrides'].items():
        if isinstance(value, dict):
            walking[key].update(value)
        else:
            walking[key] = value
    validate_settings(walking)
    for section in ('planning', 'test'):
        for key, value in tuning[section].items():
            valid = isinstance(value, (int, float)) and not isinstance(value, bool) and np.isfinite(value)
            if not valid or (value < 0 if key == 'minimum_swing_margin' else value <= 0):
                raise ValueError('台阶参数必须为正有限数值，摆腿余量可为零')
    p = tuning['planning']
    if p['lift_fraction']+p['advance_fraction'] >= 1 or p['touchdown_fraction'] >= 1:
        raise ValueError('台阶摆腿分段比例无效')
    if p['target_margin'] <= p['support_margin'] or not isinstance(p['maximum_step_count'], int):
        raise ValueError('重心目标余量或阶数无效')
    return walking, tuning


def supported_moment(arms: np.ndarray, force: np.ndarray, moment: np.ndarray,
                     margin: float) -> np.ndarray:
    # 三足时先约束压力中心，避免负法向力被裁零后卸载仍须接地的支撑足。
    if len(arms) != 3 or force[2] <= 0.:
        return moment
    z = float(np.mean(arms[:, 2]))
    cop = np.array([-(moment[1]-z*force[0]), moment[0]+z*force[1]])/force[2]
    feasible = support_target(cop, arms[:, :2], margin)
    bounded = moment.copy()
    bounded[:2] = [feasible[1]*force[2]-z*force[1], -feasible[0]*force[2]+z*force[0]]
    return bounded


class StairsCore(SlopeCore):
    def __init__(self, robot: ET.Element, names: list[str], cfg: dict[str, Any], data: dict[str, Any]) -> None:
        walking, self.stairs_tuning = settings_stairs()
        LocomotionCore.__init__(self, robot, names, cfg, walking)
        p, g = self.stairs_tuning['planning'], data['config']['geometry']
        if data['scene'] != 'stairs' or g['step_height'] > p['maximum_step_height'] or g['step_count'] > p['maximum_step_count']:
            raise ValueError('台阶几何超过当前已配置控制范围')
        self.terrain = data
        self.mass_model = MassModel(robot, names)
        self.com = np.zeros(3)
        self.pitch_reference = self.pitch_velocity = self.vertical_velocity = 0.
        self.body_rotation = np.eye(3)
        self.foot_forces = np.zeros((4, 3))
        self.slope_tuning = dict(adaptation=dict(reset_ground_tolerance=p['reset_ground_tolerance'], friction_safety_factor=p['friction_safety_factor']))

    def receive(self, values: list[float], now: float) -> None:
        if values and values[0] < 0:
            raise ValueError('台阶入口只支持正向上阶')
        super().receive(values, now)

    def initialize_gait(self, state: Feedback, now: float) -> None:
        LocomotionCore.initialize_gait(self, state, now)
        self.gait = StairsGait(self.walking, self.world_feet(state), state.position,
            self.heading, now, self.terrain, self.stairs_tuning['planning'])

    def motion_references(self, state: Feedback, now: float, dt: float) -> None:
        c, gait = self.walking, self.gait
        self.com = state.position+state.rotation@self.mass_model.center(state.q)
        desired = self.commanded if now-self.command_stamp <= c['command_timeout'] else 0.
        self.speed += float(np.clip(desired-self.speed, -c['acceleration']*dt, c['acceleration']*dt))
        if not gait.blocked:
            self.path += self.heading@np.array([self.speed*dt, 0., 0.])
        gait.com, gait.contacts, gait.path = self.com, state.contacts, self.path
        gait.velocity = state.velocity[:2]
        feet = gait.update(now, dt, self.speed, desired, state.position, state.velocity[0], self.world_feet(state))
        # 机身原点目标扣除真实质量重心偏置，支撑检查使用全身 COM 而非 base 点。
        self.anchor[:2] = self.path[:2]+gait.shift-(self.com-state.position)[:2]
        self.surface_reference(dt)
        weights = gait.active.astype(float)
        if gait.stage == 'settle':
            # 持续四足接触后才渐变回机身参考，触地瞬间仍保持实际位姿下的足端目标。
            weights[gait.leg] = 1.-smooth(gait.landing_stable/self.stairs_tuning['planning']['landing_blend_seconds'])
        self.set_targets(feet, np.r_[self.anchor[:2], self.height_reference], self.body_rotation, dt, state, weights)

    def surface_reference(self, dt: float) -> None:
        p, c = self.stairs_tuning['planning'], self.walking
        feet = self.gait.feet.copy()
        if np.any(self.gait.active):
            feet[self.gait.leg] = self.gait.ends[self.gait.leg]
        xs, zs = feet[:, 0], feet[:, 2]-c['contact_height']
        grade = float(np.dot(xs-xs.mean(), zs-zs.mean())/max(np.sum((xs-xs.mean())**2), 1e-10))
        wanted = float(np.clip(-np.arctan(grade), -p['maximum_pitch'], p['maximum_pitch']))
        delta = float(np.clip(wanted-self.pitch_reference, -p['pitch_rate']*dt, p['pitch_rate']*dt))
        self.pitch_reference += delta
        self.pitch_velocity = delta/dt
        self.body_rotation = self.heading@pitch_rotation(self.pitch_reference)
        dz = float(np.clip(c['height']+np.mean(zs)-self.height_reference, -c['height_rate']*dt, c['height_rate']*dt))
        self.height_reference += dz
        self.vertical_velocity = dz/dt

    def distribute(self, state: Feedback, force: np.ndarray, moment: np.ndarray) -> np.ndarray:
        # 引力作用于全身 COM，补偿其相对 base 的力矩。
        moment = moment+np.cross(self.com-state.position, [0., 0., self.mass*self.cfg['gravity']])
        # 保留合力与原增益，仅将三足姿态力矩投影到原支撑余量允许的范围。
        arms = self.world_feet(state)[~self.gait.active]-state.position
        moment = supported_moment(arms, force, moment, self.stairs_tuning['planning']['support_margin'])
        weights = np.ones(4)
        if isinstance(self.gait, StairsGait) and self.gait.stage == 'settle':
            # 承重与落脚 IK 共用连续接触相位，避免首帧按四足分配而卸载旧支撑足。
            weights[self.gait.leg] = smooth(self.gait.landing_stable/self.stairs_tuning['planning']['landing_blend_seconds'])
        return super().distribute(state, force, moment, weights)

    def reference_velocity(self) -> np.ndarray:
        # 支撑力阻尼跟随实际规划的平移，避免横移时仍把期望速度当成零。
        if not isinstance(self.gait, StairsGait):
            return super().reference_velocity()
        velocity = self.heading@np.array([0. if self.gait.blocked else self.speed, 0., 0.])
        return np.r_[velocity[:2]+self.gait.shift_velocity, self.vertical_velocity]
