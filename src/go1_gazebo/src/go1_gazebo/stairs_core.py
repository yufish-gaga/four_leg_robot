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
from go1_gazebo.contact_forces import bounded_vertical_forces
from go1_gazebo.stance_reference import grounded_stance
from go1_gazebo.support_recovery import recovery_pressures

def settings_stairs(profile: str = 'stairs.yaml') -> tuple[dict[str, Any], dict[str, Any]]:
    # 独立起步与组合入阶的足型不同，按场景加载已分别验证的参数，规划及保护逻辑共用。
    if profile not in ('stairs.yaml', 'combined_stairs.yaml'):
        raise ValueError('未知台阶参数档位')
    tuning = yaml.safe_load((Path(get_package_share_directory('go1_gazebo'))/'config'/profile).read_text())
    walking = copy.deepcopy(settings())
    for key, value in tuning['walking_overrides'].items():
        if isinstance(value, dict):
            walking[key].update(value)
        else:
            walking[key] = value
    validate_settings(walking)
    for section in ('planning', 'test'):
        for key, value in tuning[section].items():
            if section == 'planning' and key in ('constrained_force_allocation', 'continuous_surface_preview', 'continuous_landing_handoff', 'contact_aware_reference', 'continuous_support_preview', 'liftoff_attitude_gate', 'centroid_feedback'):
                if not isinstance(value, bool):
                    raise ValueError('接触力约束开关必须为布尔值')
                continue
            valid = isinstance(value, (int, float)) and not isinstance(value, bool) and np.isfinite(value)
            zero_allowed = ('minimum_swing_margin', 'stance_height_feedback', 'support_recovery_force')
            if not valid or (value < 0 if key in zero_allowed else value <= 0):
                raise ValueError('台阶参数必须为正有限数值，摆腿余量可为零')
    p = tuning['planning']
    if p['continuous_support_preview'] and not (p['continuous_landing_handoff'] and p['contact_aware_reference']):
        raise ValueError('连续支撑预览需要连续 IK 交接与实测支撑区恢复同时开启')
    if p['continuous_support_preview'] and p['landing_blend_seconds'] <= p['landing_stable_seconds']:
        raise ValueError('连续支撑预览需要正的稳定确认至交接结束时间窗口')
    if not 0. <= p['stance_height_feedback'] <= 1.:
        raise ValueError('支撑足竖直补偿增益必须位于 [0,1]')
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
        self.reference_dt = dt
        if self.stairs_tuning['planning']['centroid_feedback']:
            local, relative = self.mass_model.center_state(state.q, state.dq)
            self.com_velocity = state.velocity+state.rotation@(np.cross(state.omega,local)+relative)
        else:
            local, self.com_velocity = self.mass_model.center(state.q), None
        self.com = state.position+state.rotation@local
        desired = self.commanded if now-self.command_stamp <= c['command_timeout'] else 0.
        self.speed += float(np.clip(desired-self.speed, -c['acceleration']*dt, c['acceleration']*dt))
        if not gait.blocked and not gait.recovering_support:
            self.path += self.heading@np.array([self.speed*dt, 0., 0.])
        gait.com, gait.contacts, gait.path = self.com, state.contacts, self.path
        gait.velocity = state.velocity[:2]
        # 横滚角与绕路线前向轴的角速度共同描述起脚前机身是否仍在倾转。
        gait.body_roll = float(state.angles[0])
        gait.body_roll_rate = float(self.heading[:, 0]@(state.rotation@state.omega))
        feet = gait.update(now, dt, self.speed, desired, state.position, state.velocity[0], self.world_feet(state))
        # 机身原点目标扣除真实质量重心偏置，支撑检查使用全身 COM 而非 base 点。
        self.anchor[:2] = self.path[:2]+gait.shift-(self.com-state.position)[:2]
        self.surface_reference(dt)
        weights = gait.active.astype(float)
        if gait.stage == 'settle':
            # 持续四足接触后才渐变回机身参考，触地瞬间仍保持实际位姿下的足端目标。
            weights[gait.leg] = self.landing_feedback_weight()
        reference = np.r_[self.anchor[:2], self.height_reference]
        # 支撑足保持水平路径约束，竖直方向避免参考姿态误差主动把脚提离踏面。
        p = self.stairs_tuning['planning']
        targets = grounded_stance(feet, reference, self.body_rotation, state, weights,
            p['stance_height_feedback'], p['stance_height_limit'])
        self.set_targets(targets, reference, self.body_rotation, dt, state, weights)

    def landing_feedback_weight(self) -> float:
        # 接触确认负责能否迈下一腿，坐标交接的连续进度负责 IK，不能用清零的计时直接切换参考。
        p, gait = self.stairs_tuning['planning'], self.gait
        elapsed = gait.landing_blend_elapsed if p['continuous_landing_handoff'] else gait.landing_stable
        return 1.-smooth(elapsed/p['landing_blend_seconds'])

    def surface_reference(self, dt: float) -> None:
        p, c = self.stairs_tuning['planning'], self.walking
        feet = self.gait.feet.copy()
        if np.any(self.gait.active):
            leg = self.gait.leg
            if p['continuous_surface_preview']:
                # 借鉴连续机身轨迹规划：抬脚首帧不立即使用未来落脚高度/俯仰。
                phase = self.gait.elapsed/c['crawl']['swing_seconds']
                feet[leg] = self.gait.starts[leg]+smooth(phase)*(self.gait.ends[leg]-self.gait.starts[leg])
            else:
                feet[leg] = self.gait.ends[leg]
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
        arm_force = np.array([0., 0., self.mass*self.cfg['gravity']])
        if self.stairs_tuning['planning']['centroid_feedback']:
            # 水平位置已是 COM 误差，速度也改用同一个物理点；竖直仍跟踪原 base 高度。
            force = force.copy()
            force[:2] += np.asarray(self.walking['body_kd'])[:2]*(state.velocity[:2]-self.com_velocity[:2])
            arm_force = force
        moment = moment+np.cross(self.com-state.position, arm_force)
        # 保留合力与原增益，仅将三足姿态力矩投影到原支撑余量允许的范围。
        supports = ~self.gait.active.copy()
        # 新足尚未完成承重渐变时仍约束旧三足，避免触地首帧解除约束而卸载旧支撑足。
        if self.gait.stage == 'settle' and self.gait.touchdown_stable < self.stairs_tuning['planning']['landing_blend_seconds']:
            supports[self.gait.leg] = False
        arms = self.world_feet(state)[supports]-state.position
        moment = supported_moment(arms, force, moment, self.stairs_tuning['planning']['support_margin'])
        weights = np.ones(4)
        if isinstance(self.gait, StairsGait) and self.gait.stage == 'settle':
            # 自身持续触地即可渐进承重；四足确认仍独立约束 IK 恢复和下一次起脚。
            weights[self.gait.leg] = smooth(self.gait.touchdown_stable/self.stairs_tuning['planning']['landing_blend_seconds'])
        efforts = super().distribute(state, force, moment, weights)
        return efforts+self.recover_support(state)

    def recover_support(self, state: Feedback) -> np.ndarray:
        # 旧支撑和新落脚一视同仁，只以实测接触判断恢复需要，四足门控仍独立生效。
        p, gait = self.stairs_tuning['planning'], self.gait
        if p['support_recovery_force'] <= 0.:
            return np.zeros(12)
        if getattr(self, 'recovery_gait', None) is not gait:
            self.recovery_gait, self.recovery_forces = gait, np.zeros(4)
        self.recovery_forces = recovery_pressures(self.recovery_forces, state.contacts,
            gait.active, self.foot_forces[:, 2], getattr(self, 'reference_dt', 1./self.cfg['control_rate']),
            p['support_recovery_force'], p['support_recovery_rate'], self.walking['maximum_foot_force'])
        extra = np.column_stack([np.zeros((4, 2)), self.recovery_forces])
        self.foot_forces += extra
        # 通过原关节力矩通道驱动足端向下，没有额外外力或位姿重置。
        return np.asarray([-m.jacobian(q).T@(state.rotation.T@f)
            for m, q, f in zip(self.models, state.q.reshape(4, 3), extra)]).ravel()

    def reference_velocity(self) -> np.ndarray:
        # 支撑力阻尼跟随实际规划的平移，避免横移时仍把期望速度当成零。
        if not isinstance(self.gait, StairsGait):
            return super().reference_velocity()
        velocity = self.heading@np.array([0. if self.gait.blocked or self.gait.recovering_support else self.speed, 0., 0.])
        return np.r_[velocity[:2]+self.gait.shift_velocity, self.vertical_velocity]

    def normal_forces(self, arms: np.ndarray, force: np.ndarray,
                      moment: np.ndarray, weights: np.ndarray) -> np.ndarray:
        # 仅台阶步态启用，组合路线的平地与坡面仍使用原分配。
        if (isinstance(self.gait, StairsGait)
                and self.stairs_tuning['planning'].get('constrained_force_allocation', False)):
            return bounded_vertical_forces(arms, force, moment, weights, self.walking['maximum_foot_force'])
        return super().normal_forces(arms, force, moment, weights)

