"""接触确认驱动的单腿爬行：支撑转移、抬高、越障、下降、落脚确认。"""
from typing import Any

import numpy as np

from go1_gazebo.gait import Gait, triangle_margin
from go1_gazebo.kinematics import Vector
from go1_gazebo.stairs_geometry import clearance_timing, continuous_support_target, safe_landing, swing_point
from go1_gazebo.terrain_config import height
from go1_gazebo.support_reference import contact_reference, support_preview


class StairsGait(Gait):
    def __init__(self, cfg: dict[str, Any], feet: Vector, position: Vector,
                 heading: Vector, now: float, data: dict[str, Any], planning: dict[str, Any]) -> None:
        super().__init__(cfg, feet, position, heading, now)
        self.data, self.planning = data, planning
        self.stage, self.leg, self.order_index = 'transfer', cfg['crawl']['order'][0], 0
        self.elapsed = self.waiting = self.support_lost = 0.
        self.blocked = False
        self.contacts = np.ones(4)
        self.com = position.copy()
        self.velocity = np.zeros(2)
        self.support_stable = 0.
        self.body_roll = self.body_roll_rate = 0.
        self.liftoff_attitude_ready = True
        self.landing_stable = 0.
        self.landing_blend_elapsed = 0.
        self.touchdown_stable = 0.
        self.shift_velocity = np.zeros(2)
        self.recovering_support = False
        self.preview_distance = 0.
        self.preview_distances = (0., 0.)
        self.support_preview_fraction = 0.
        self.path = position.copy()
        self.margin = 0.
        self.peak = 0.
        self.swing_timing = (0., planning['lift_fraction']+planning['advance_fraction'])
        self.event_id = 0
        self.event: dict[str, Any] = {}
        self.lift_count = self.touchdown_count = self.early_count = 0

    def switch(self, trot: bool) -> None:
        if trot:
            raise ValueError('台阶入口仅允许低速单腿爬行')
        super().switch(False)

    def record(self, kind: str, now: float, actual: Vector) -> None:
        self.event_id += 1
        self.event = dict(id=self.event_id, kind=kind, time=now, leg=self.leg,
            com=self.com.tolist(), margin=self.margin, target=self.ends[self.leg].tolist(),
            actual=actual[self.leg].tolist(), body_roll=self.body_roll,
            body_roll_rate=self.body_roll_rate, attitude_ready=self.liftoff_attitude_ready)

    def body_shift(self, dt: float, moving: bool, actual: Vector) -> None:
        if moving or np.any(self.active):
            # 新足完成承重及 IK 渐变后，才按下一支撑区转移，避免仍在卸载时提前换向。
            settled = max(self.planning['landing_stable_seconds'], self.planning['landing_blend_seconds'])
            leg = (self.cfg['crawl']['order'][(self.order_index+1) % 4]
                   if self.stage == 'settle' and self.landing_stable >= settled else self.leg)
            triangle = np.delete(actual[:, :2], leg, axis=0)
            target = continuous_support_target(self.path[:2], triangle, self.heading,
                self.preview_distance, self.planning['target_margin'], self.planning['maximum_lateral_shift'])-self.path[:2]
            self.margin = triangle_margin(self.com[:2], triangle)
        else:
            target = np.zeros(2)
        self.support_preview_fraction = 0.
        if (self.planning['continuous_support_preview'] and self.stage == 'settle'
                and moving and np.all(self.contacts)):
            # IK 的单调交接进度避免缺接触后预览回跳；缺接触时由下方实测支撑恢复覆盖。
            next_leg = self.cfg['crawl']['order'][(self.order_index+1) % 4]
            target, self.support_preview_fraction = support_preview(self.path, actual, self.heading,
                (self.leg, next_leg), self.preview_distances, self.landing_blend_elapsed, self.planning)
        self.recovering_support = False
        if self.planning['contact_aware_reference']:
            target, self.recovering_support = contact_reference(target, self.shift, self.path, actual,
                self.contacts, self.active, self.heading, self.planning)
        # 同时限制横移速度与加速度，换腿时不再瞬间反向或急停。
        p = self.planning
        wanted = np.clip((target-self.shift)/p['shift_filter_seconds'], -p['shift_rate'], p['shift_rate'])
        self.shift_velocity += np.clip(wanted-self.shift_velocity, -p['shift_acceleration']*dt,
                                       p['shift_acceleration']*dt)
        self.shift += self.shift_velocity*dt

    def landing(self, leg: int, position: Vector, speed: float, measured_speed: float) -> Vector:
        stance = 4*self.cfg['crawl']['step_seconds']-self.cfg['crawl']['swing_seconds']
        offset = self.home[leg].copy()
        # 参考 Unitree FeetEndCal 的摆腿前进预测，并保留踏面安全裁剪。
        offset[0] += speed*(stance/2+self.cfg['crawl']['swing_seconds'])
        target = self.path+self.heading@offset
        target = safe_landing(self.data, self.starts[leg], target, self.planning['maximum_stride'], self.planning['foothold_tracking_margin'])
        target[2] += self.cfg['contact_height']
        return target

    def begin_swing(self, now: float, speed: float, actual: Vector) -> None:
        self.starts[self.leg] = actual[self.leg]
        # 起脚首帧即输出实际起点，避免逆解换基准时继续追逐旧支撑落点。
        self.feet[self.leg] = self.starts[self.leg]
        self.ends[self.leg] = self.landing(self.leg, self.path, speed, speed)
        lo, hi = sorted([self.starts[self.leg, 0], self.ends[self.leg, 0]])
        obstacles = [s['z0'] for s in self.data['segments'] if s['x0'] <= hi and s['x1'] >= lo]
        radius = self.data['config']['robot']['foot_radius']
        self.peak = max(*obstacles, self.starts[self.leg, 2]-radius, self.ends[self.leg, 2]-radius)+radius+self.planning['swing_clearance']
        # 净空时序由当前实际起点、可达落点和真实立面求出，不增加经验相位参数。
        self.swing_timing = clearance_timing(self.data, self.starts[self.leg], self.ends[self.leg], self.planning)
        self.active[self.leg] = True
        self.stage, self.elapsed, self.waiting = 'swing', 0., 0.
        self.support_stable = self.support_lost = 0.
        self.landing_stable = 0.
        self.landing_blend_elapsed = 0.
        self.touchdown_stable = 0.
        self.lifted[self.leg] = now
        self.lift_count += 1
        self.record('lift', now, actual)

    def ready_to_lift(self, actual: Vector) -> bool:
        supports = np.delete(self.contacts, self.leg)
        # 静态 COM 余量之外，短时外推也须位于支撑三角形，且连续保持接触后才起脚。
        projected = self.com[:2]+self.velocity*self.planning['balance_horizon']
        forecast = triangle_margin(projected, np.delete(actual[:, :2], self.leg, axis=0))
        ready = min(self.margin, forecast) >= self.planning['support_margin'] and np.all(supports)
        # 接触与 COM 安全还不足以描述横滚动量；不在明显倾转时主动撤掉第四个支撑。
        p = self.planning
        self.liftoff_attitude_ready = (not p['liftoff_attitude_gate'] or
            (abs(self.body_roll) <= p['maximum_liftoff_roll']
             and abs(self.body_roll_rate) <= p['maximum_liftoff_roll_rate']))
        return bool(ready and self.liftoff_attitude_ready)

    def transfer(self, now: float, dt: float, speed: float, moving: bool, actual: Vector) -> None:
        c = self.cfg['crawl']
        self.elapsed += dt
        if not moving:
            # 零指令后仍需等速度参考归零，不能提前向任务节点报告站稳。
            self.state = 'standing' if abs(speed) <= self.cfg['velocity_epsilon'] else 'stopping'
            self.blocked, self.elapsed = False, 0.
            self.support_stable = 0.
            return
        ready = self.ready_to_lift(actual)
        # 转移与连续安全确认并行；条件失效仍清零，最短转移时间不变。
        self.support_stable = self.support_stable+dt if ready else 0.
        if self.elapsed < c['transfer_seconds']:
            self.blocked = False
            return
        self.blocked = not ready or self.support_stable < self.planning['support_stable_seconds']
        if self.blocked:
            self.waiting += dt
            if self.waiting > self.planning['transfer_timeout']:
                raise ValueError('com_transfer_timeout')
            return
        self.begin_swing(now, speed, actual)

    def swing(self, now: float, dt: float, actual: Vector) -> None:
        c, p = self.cfg['crawl'], self.planning
        self.elapsed += dt
        phase = min(self.elapsed/c['swing_seconds'], 1.)
        self.phase = phase
        self.feet[self.leg] = swing_point(self.starts[self.leg], self.ends[self.leg], phase, self.peak, p, self.swing_timing)
        if not np.all(np.delete(self.contacts, self.leg)):
            self.support_lost += dt
            if self.support_lost > p['support_loss_timeout']:
                raise ValueError('support_contact_loss')
        else:
            self.support_lost = 0.
        contact = self.contacts[self.leg] and self.elapsed > p['contact_guard']
        if contact:
            foot, end = actual[self.leg], self.ends[self.leg]
            valid = (phase >= p['touchdown_fraction'] and np.linalg.norm(foot[:2]-end[:2]) <= p['touchdown_tolerance']
                     and abs(foot[2]-end[2]) <= p['contact_height_tolerance'])
            if not valid:
                self.record('kick_or_early_contact', now, actual)
                raise ValueError('kick_or_early_contact')
            self.feet[self.leg] = actual[self.leg]
            self.active[self.leg] = False
            self.touchdown_count += 1
            self.early_count += int(phase < 1.)
            self.record('touchdown', now, actual)
            self.stage, self.elapsed, self.blocked = 'settle', 0., False
        elif phase >= 1.:
            self.blocked = True
            extra = self.elapsed-c['swing_seconds']
            self.feet[self.leg, 2] -= p['search_depth']*min(extra/p['touchdown_timeout'], 1.)
            if extra > p['touchdown_timeout']:
                self.record('missed_touchdown', now, actual)
                raise ValueError('missed_touchdown')

    def confirm_landing(self, dt: float) -> None:
        # 连续确认服务安全门控，累积交接进度服务参考连续性，二者不能共用清零语义。
        if self.stage != 'settle':
            return
        self.landing_stable = self.landing_stable+dt if np.all(self.contacts) else 0.
        # 新足承重仅依赖自身持续接触，旧足短暂离地不得把新足锁在零承重。
        self.touchdown_stable = self.touchdown_stable+dt if self.contacts[self.leg] else 0.
        if self.planning['continuous_landing_handoff']:
            # IK 交接只在四足接触时进展，丢接触暂停而非瞬间回跳到实际机身坐标系。
            if np.all(self.contacts):
                self.landing_blend_elapsed = min(self.planning['landing_blend_seconds'], self.landing_blend_elapsed+dt)

    def update(self, now: float, dt: float, speed: float, desired: float,
               position: Vector, measured_speed: float, actual_feet: Vector) -> Vector:
        moving = abs(desired) > self.cfg['velocity_epsilon']
        # 下一支撑三角形开始预转移时，同步预留下一腿完整摆腿所需的前进空间。
        preview_next = (self.stage == 'settle' and np.all(self.contacts)
                        and self.landing_stable+dt >= max(self.planning['landing_stable_seconds'],
                                                        self.planning['landing_blend_seconds']))
        # 当前腿刚触地时仍没有剩余摆腿，不能提前套用下一腿的预测。
        remaining = (self.cfg['crawl']['swing_seconds'] if preview_next else
                     0. if self.stage == 'settle' else
                     max(self.cfg['crawl']['swing_seconds']-self.elapsed, 0.)
                     if self.stage == 'swing' else self.cfg['crawl']['swing_seconds'])
        self.preview_distance = max(speed, 0.)*(remaining+self.planning['balance_horizon'])
        self.preview_distances = (max(speed, 0.)*self.planning['balance_horizon'],
            max(speed, 0.)*(self.cfg['crawl']['swing_seconds']+self.planning['balance_horizon']))
        self.confirm_landing(dt)
        self.body_shift(dt, moving, actual_feet)
        if self.state == 'standing' and not moving:
            return self.feet.copy()
        self.state = 'walking' if moving else 'stopping'
        if self.stage == 'transfer':
            self.transfer(now, dt, speed, moving, actual_feet)
        elif self.stage == 'swing':
            self.swing(now, dt, actual_feet)
        else:
            # 首次触地可能仍在踏面上方，限速降到规划高度，避免锁存悬空支撑点。
            self.feet[self.leg, 2] -= float(np.clip(self.feet[self.leg, 2]-self.ends[self.leg, 2],
                0., self.planning['settling_descent_rate']*dt))
            self.elapsed += dt
            settle = self.cfg['crawl']['step_seconds']-self.cfg['crawl']['transfer_seconds']-self.cfg['crawl']['swing_seconds']
            # 渐变未完成不得切换下一腿，接触短暂丢失后也须重新稳定。
            stable = self.landing_stable >= max(self.planning['landing_stable_seconds'],
                                                self.planning['landing_blend_seconds'])
            if self.elapsed >= settle and stable:
                self.order_index = (self.order_index+1) % 4
                self.leg = self.cfg['crawl']['order'][self.order_index]
                self.stage, self.elapsed = 'transfer', 0.
                if not moving and abs(speed) <= self.cfg['velocity_epsilon']:
                    self.state = 'standing'
            elif self.elapsed >= settle:
                self.blocked = True
                if self.elapsed > settle+self.planning['touchdown_timeout']:
                    raise ValueError('unstable_touchdown')
        return self.feet.copy()
