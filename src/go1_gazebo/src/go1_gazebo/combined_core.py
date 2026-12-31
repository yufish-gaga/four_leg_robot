"""组合控制仅交接规划状态，保留同一个 PD、保护、关节参考和世界足端。"""
from typing import Any
import xml.etree.ElementTree as ET

import numpy as np

from go1_gazebo.combined_route import CombinedRoute, settings_combined
from go1_gazebo.locomotion_core import LocomotionCore, settings
from go1_gazebo.slope_core import SlopeCore, SlopeGait, settings_slope
from go1_gazebo.stairs_core import StairsCore, settings_stairs
from go1_gazebo.stairs_gait import StairsGait
from go1_gazebo.stairs_geometry import MassModel
from go1_gazebo.standing_core import Feedback


class CombinedCore(StairsCore):
    def __init__(self, robot: ET.Element, names: list[str], cfg: dict[str, Any], data: dict[str, Any]) -> None:
        walking, self.slope_tuning = settings_slope()
        LocomotionCore.__init__(self, robot, names, cfg, walking)
        self.slope_walking = walking
        # 组合仍用坡面步频，因此按原坡面到速时间缩放加速度，不套用更快的平地节奏。
        flat = settings()
        self.combined_tuning = settings_combined()
        limit = max(self.combined_tuning['route'][key] for key in ('flat_velocity', 'platform_velocity'))
        if limit > flat['maximum_velocity']:
            raise ValueError('组合平地速度超过独立平地的已配置范围')
        self.flat_walking = dict(walking, maximum_velocity=limit,
            acceleration=walking['acceleration']*limit/walking['maximum_velocity'])
        self.walking = self.flat_walking
        # 组合路线沿用入阶脚型对应的参数，不套用独立起步的竖直阻尼档位。
        self.stairs_walking, self.stairs_tuning = settings_stairs('combined_stairs.yaml')
        g, p = data['config']['geometry'], self.stairs_tuning['planning']
        if (data['scene'] != 'combined' or g['step_height'] > p['maximum_step_height']
                or g['step_count'] > p['maximum_step_count']
                or g['slope_angle_deg'] > self.slope_tuning['adaptation']['maximum_slope_deg']):
            raise ValueError('组合场景超出已验收单地形控制范围')
        self.terrain = data
        # 爬行规划只看到平台以后的水平踏面，不能把过去的坡面当成水平候选落脚区。
        self.stair_view = dict(data, segments=[s for s in data['segments'] if s['name'] not in ('approach', 'ramp')])
        self.mass_model = MassModel(robot, names)
        self.com = np.zeros(3)
        self.pitch_reference = self.pitch_velocity = self.vertical_velocity = 0.
        self.body_rotation = np.eye(3)
        self.foot_forces = np.zeros((4, 3))
        self.route = CombinedRoute(data, self.combined_tuning['route'], self.flat_walking)
        self.handoffs: list[dict[str, Any]] = []
        self.activations = 0
        self.effective_command = 0.
        self.alignment_distance = 0.
        self.alignment_remaining = 0.
        self.trot_home = np.zeros((4, 3))
        self.exit_center: np.ndarray | None = None

    def start(self, state: Feedback, now: float) -> None:
        # 起点安全复位仍从平地速度包络开始，不沿用上一次任务的爬行参数。
        self.walking = self.flat_walking
        SlopeCore.start(self, state, now)
        self.route = CombinedRoute(self.terrain, self.combined_tuning['route'], self.flat_walking)
        self.handoffs = []
        self.exit_center = None
        self.alignment_distance = self.alignment_remaining = 0.
        self.activations += 1

    def initialize_gait(self, state: Feedback, now: float) -> None:
        SlopeCore.initialize_gait(self, state, now)

    def handoff(self, kind: str, state: Feedback, now: float, rolling: bool = False) -> None:
        old_feet = self.gait.feet.copy()
        before = np.r_[self.anchor[:2], self.height_reference]
        if kind == 'trot':
            if isinstance(self.gait, StairsGait):
                # 台阶的 path 指向质量重心；恢复对角步态前转换回同一机身参考，足端不动。
                if rolling:
                    # 用楼梯路线的横向中心逐步消除最后一次换重心留下的偏移。
                    self.exit_center = self.path[:2].copy()
                self.path[:2] = before[:2]
                self.walking = self.flat_walking
                self.gait = SlopeGait(self.walking, old_feet, self.path, self.heading, now, self.terrain)
                # 逐腿落回入阶前的对称足型；当前足端不动，避免把爬行横移固化到高速步态。
                self.gait.home = self.trot_home.copy()
            self.gait.switch(True)
        else:
            # 保持既有路线坐标，在新步态横移初值中补偿 COM 偏置，避免交接帧目标突移。
            self.trot_home = self.gait.home.copy()
            self.walking = self.stairs_walking
            self.gait = StairsGait(self.walking, old_feet, self.path, self.heading,
                now, self.stair_view, self.stairs_tuning['planning'])
            # 少收脚后保留实际足端，后续落脚仍朝原中性足型收敛，避免把前偏足型带完整段楼梯。
            if self.combined_tuning['route']['entry_stop_retraction_scale'] < 1.0:
                self.gait.home = self.trot_home.copy()
            self.gait.shift = before[:2]-self.path[:2]+(state.rotation@self.mass_model.center(state.q))[:2]
        self.handoffs.append(dict(time=now, kind=kind, rolling_exit=rolling,
            position=state.position.tolist(), rear_foot_x=float(np.min(self.world_feet(state)[:, 0])),
            tilt=state.tilt, roll_rate=float(self.heading[:, 0]@(state.rotation@state.omega)),
            landing_complete=not rolling or self.route.exit_platform_ready(old_feet),
            contacts=state.contacts.tolist(), measured_speed=float(np.linalg.norm(state.velocity)),
            filtered_speed=self.speed, planned_contacts=(~self.gait.active).astype(int).tolist(),
            foot_reference_jump=float(np.max(np.linalg.norm(self.gait.feet-old_feet, axis=1))),
            alignment_distance=self.alignment_distance, alignment_remaining=self.alignment_remaining,
            body_reference_before=before.tolist()))

    def align_support(self, state: Feedback, dt: float) -> None:
        # 四足实接触且静止时平滑校准世界参考；机身和足端共同平移，保持相对 IK 连续。
        error = self.world_feet(state)[:, :2]-self.gait.feet[:, :2]
        norms = np.linalg.norm(error, axis=1)
        c = self.combined_tuning['route']
        delta = error*np.minimum(1., c['anchor_alignment_rate']*dt/np.maximum(norms, 1e-10))[:, None]
        self.gait.feet[:, :2] += delta
        translation = np.mean(delta, axis=0)
        self.path[:2] += translation
        self.alignment_distance += float(np.linalg.norm(translation))
        self.alignment_remaining = float(np.max(np.linalg.norm(error-delta, axis=1)))

    def rolling_exit_speed(self, state: Feedback) -> float | None:
        gait, c = self.gait, self.route.cfg
        # transfer 只会在末腿完成四足确认和承重交接后进入。留在 settle 则继续楼梯控制。
        if (not isinstance(gait, StairsGait) or gait.stage != 'transfer' or np.any(gait.active)
                or gait.recovering_support or self.speed <= self.walking['velocity_epsilon']
                or gait.landing_stable < max(gait.planning['landing_stable_seconds'],
                                             gait.planning['landing_blend_seconds'])
                or not self.route.exit_platform_ready(gait.feet)):
            return None
        roll_rate = abs(float(self.heading[:, 0]@(state.rotation@state.omega)))
        if state.tilt > c['exit_handoff_max_tilt'] or roll_rate > c['exit_handoff_max_roll_rate']:
            return None
        return self.speed

    def center_exit_path(self, dt: float) -> None:
        if self.exit_center is not None and self.route.stage in ('finish', 'goal_brake'):
            # 仅消除横向偏移，纵向继续按对角步态的限加速度参考前进。
            lateral = self.heading[:2, 1]
            delta = float((self.exit_center-self.path[:2])@lateral)
            bound = self.route.cfg['exit_centering_rate']*dt
            self.path[:2] += lateral*float(np.clip(delta, -bound, bound))

    def motion_references(self, state: Feedback, now: float, dt: float) -> None:
        enabled = self.commanded > self.walking['velocity_epsilon'] and now-self.command_stamp <= self.walking['command_timeout']
        quiet = self.gait.state == 'standing' and not np.any(self.gait.active) and abs(self.speed) <= self.walking['velocity_epsilon']
        if self.route.stage in ('transfer_brake', 'exit_brake') and quiet and np.all(state.contacts):
            self.align_support(state, dt)
            quiet = self.alignment_remaining <= self.combined_tuning['route']['anchor_alignment_tolerance']
        rolling_speed = (self.rolling_exit_speed(state)
                         if self.route.stage in ('stairs', 'exit_brake') else None)
        limit, kind = self.route.update(now, state.position, state.velocity, state.contacts,
            self.world_feet(state), quiet, enabled, rolling_exit_speed=rolling_speed)
        if kind is not None:
            rolling = kind == 'trot' and self.route.stage == 'finish' and rolling_speed is not None
            self.handoff(kind, state, now, rolling)
        self.center_exit_path(dt)
        if not isinstance(self.gait, StairsGait):
            # 只更换速度包络；相位、在途摆腿及世界足端保持连续。
            self.walking = self.flat_walking if self.route.stage in ('ready', 'flat', 'platform', 'transfer_brake', 'finish', 'goal_brake', 'finished') else self.slope_walking
            self.gait.cfg = self.walking
            # 只调整入阶停车的后收幅度；坡面、终点停车和非零指令保持原目标。
            self.gait.stop_retraction_scale = (self.combined_tuning['route']['entry_stop_retraction_scale']
                if self.route.stage == 'transfer_brake' else 1.0)
            self.gait.forward_stop = (self.route.stage == 'transfer_brake'
                and self.combined_tuning['route']['entry_forward_stop'])
            if self.gait.forward_stop:
                self.advance_stop_reference(state, dt)
        commanded = self.commanded
        self.effective_command = min(commanded, limit) if enabled else 0.
        self.commanded = self.effective_command
        try:
            if isinstance(self.gait, StairsGait):
                StairsCore.motion_references(self, state, now, dt)
            else:
                # 楼梯控制本身已经更新重心，组合路线只在普通地形补算遥测。
                self.com = state.position+state.rotation@self.mass_model.center(state.q)
                SlopeCore.motion_references(self, state, now, dt)
        finally:
            self.commanded = commanded
        if kind is not None:
            self.handoffs[-1]['body_reference_jump'] = float(np.linalg.norm(np.r_[self.anchor[:2], self.height_reference]-self.handoffs[-1]['body_reference_before']))
        # 未完成交接时不允许对角摆腿逼近第一级立面。
        if self.route.stage in ('flat', 'slope', 'platform', 'transfer_brake') and np.max(self.world_feet(state)[:, 0]) >= self.route.steps[0]['x0']-self.combined_tuning['route']['flat_foot_margin']:
            raise ValueError('combined_transition_overrun')

    def advance_stop_reference(self, state: Feedback, dt: float) -> None:
        # 制动位置积分落后于实际机身时只向前追齐，避免归零后用位置 P 项把机身拉回。
        forward = self.heading[:, 0]
        lag = float((state.position-self.path)@forward)
        limit = self.combined_tuning['route']['entry_reference_rate']*dt
        self.path += forward*float(np.clip(lag, 0., limit))

    def surface_reference(self, dt: float) -> None:
        if isinstance(self.gait, StairsGait):
            StairsCore.surface_reference(self, dt)
        else:
            SlopeCore.surface_reference(self, dt)

    def distribute(self, state: Feedback, force: np.ndarray, moment: np.ndarray) -> np.ndarray:
        if isinstance(self.gait, StairsGait):
            return StairsCore.distribute(self, state, force, moment)
        return SlopeCore.distribute(self, state, force, moment)
