"""平地足端世界坐标规划；支撑脚固定，摆动脚用 C2 曲线连接落脚点。"""
from typing import Any

import numpy as np

from go1_gazebo.kinematics import Vector


def smooth(value: float) -> float:
    s = float(np.clip(value, 0, 1))
    return 10*s**3-15*s**4+6*s**5


def triangle_margin(point: Vector, vertices: Vector) -> float:
    # 有向边距离用于爬行起脚前的支撑三角形检查，点为机身原点的投影近似。
    offsets = vertices-np.mean(vertices, axis=0)
    order = np.argsort(np.arctan2(offsets[:, 1], offsets[:, 0]))
    polygon = vertices[order]
    distances = [float(np.cross(b-a, point-a)/max(np.linalg.norm(b-a), 1e-10))
                 for a, b in zip(polygon, np.roll(polygon, -1, axis=0))]
    return min(distances)


class Gait:
    def __init__(self, cfg: dict[str, Any], feet: Vector, position: Vector,
                 heading: Vector, now: float) -> None:
        self.cfg, self.heading = cfg, heading
        self.home = (feet-position) @ heading
        self.feet = feet.copy()
        self.starts, self.ends = feet.copy(), feet.copy()
        self.active = np.zeros(4, dtype=bool)
        self.scheduled = np.zeros(4, dtype=bool)
        self.lifted = np.full(4, now)
        self.durations = np.ones(4)
        self.kind, self.state = 'crawl', 'standing'
        self.phase = 0.0
        self.shift = np.zeros(2)
        self.waiting = 0.0
        # 减速到零后每腿再完成一次零速落脚，消除高速刹停遗留的前偏足型。
        self.has_swung = np.zeros(4, dtype=bool)
        self.capture = np.zeros(4, dtype=bool)
        self.capture_active = np.zeros(4, dtype=bool)
        self.last_requested = False
        # 默认保留原停车轨迹，仅由组合入阶控制器显式缩放向后落脚距离。
        self.stop_retraction_scale = 1.0
        # 正向停车只用于已知平坦入阶平台；普通停车继续保留原零速整理流程。
        self.forward_stop = False

    def switch(self, trot: bool) -> None:
        if self.state != 'standing' or np.any(self.active):
            raise ValueError('步态只能在站稳后切换')
        self.kind = 'trot' if trot else 'crawl'
        self.phase = 1-self.cfg['trot']['duty_factor'] if trot else 0.0
        self.scheduled[:] = False

    def capture_stop(self, requested: bool) -> bool:
        if self.forward_stop:
            self.capture[:] = self.capture_active[:] = False
            self.last_requested = requested
            return False
        if self.kind == 'trot':
            if requested:
                self.capture[:] = self.capture_active[:] = False
            elif self.last_requested:
                self.capture[:] = True
        self.last_requested = requested
        return bool(np.any(self.capture))

    def ik_weights(self, now: float) -> Vector:
        weights = self.active.astype(float)
        if self.kind == 'trot':
            # 触地坐标系渐变只占已有双支撑区间，不额外延长步态或修改支撑增益。
            blend = self.cfg['trot']['period']*(self.cfg['trot']['duty_factor']-.5)
            for leg in np.flatnonzero(self.has_swung & ~self.active):
                age = now-self.lifted[leg]-self.durations[leg]
                weights[leg] = 1.-smooth(age/blend)
        return weights

    def load_weights(self) -> Vector:
        if self.kind != 'trot' or self.state == 'standing':
            return (~self.active).astype(float)
        # 与落脚 IK 使用同一双支撑相位平滑交接承重，总竖直力仍由原分配器求解。
        c = self.cfg['trot']
        local = (self.phase+np.asarray(c['offsets'])) % 1.
        overlap = c['duty_factor']-.5
        # 新步态启动前的四足先保留原承重，实际摆过腿后才进入周期性负载交接。
        return np.array([0. if active else 1. if not used else
                         min(smooth((phase-1+c['duty_factor'])/overlap), smooth((1-phase)/overlap))
                         for phase, active, used in zip(local, self.active, self.has_swung)])

    def schedule(self, dt: float, moving: bool, body: Vector,
                 actual_feet: Vector) -> tuple[Vector, float]:
        if self.kind == 'trot':
            c = self.cfg['trot']
            self.phase = (self.phase+dt/c['period']) % 1
            local = (self.phase+np.asarray(c['offsets'])) % 1
            return local < 1-c['duty_factor'], c['period']*(1-c['duty_factor'])
        c = self.cfg['crawl']
        step = int(self.phase/c['step_seconds']) % 4
        local = self.phase % c['step_seconds']
        leg = c['order'][step]
        target = -np.sign(self.home[leg, :2])*np.asarray(c['shift']) if moving else np.zeros(2)
        self.shift += np.clip(target-self.shift, -c['shift_rate']*dt, c['shift_rate']*dt)
        margin = triangle_margin(body[:2], np.delete(actual_feet[:, :2], leg, axis=0))
        if moving and c['transfer_seconds'] <= local < c['transfer_seconds']+dt and margin < c['support_margin']:
            self.waiting += dt
            if self.waiting > c['transfer_timeout']:
                raise ValueError('爬行重心转移超时，未进入支撑三角形')
            return np.zeros(4, dtype=bool), c['swing_seconds']
        else:
            self.phase = (self.phase+dt) % (4*c['step_seconds'])
            self.waiting = 0.0
        flags = np.zeros(4, dtype=bool)
        flags[leg] = c['transfer_seconds'] <= local < c['transfer_seconds']+c['swing_seconds']
        return flags, c['swing_seconds']

    def landing(self, leg: int, position: Vector, speed: float, measured_speed: float) -> Vector:
        stance = (self.cfg['trot']['period']*self.cfg['trot']['duty_factor'] if self.kind == 'trot'
                  else 4*self.cfg['crawl']['step_seconds']-self.cfg['crawl']['swing_seconds'])
        offset = self.home[leg].copy()
        offset[0] += speed*stance/2+self.cfg['landing_velocity_gain']*(measured_speed-speed)
        target = position+self.heading@offset
        # 爬行的机身重心偏移不是路线偏移，落脚不能跟着横移而逐步收窄支撑面。
        if self.kind == 'crawl':
            target -= self.heading@np.r_[self.shift, 0.]
        target[2] = self.cfg['contact_height']
        return target

    def update(self, now: float, dt: float, speed: float, desired: float,
               position: Vector, measured_speed: float, actual_feet: Vector) -> Vector:
        requested = abs(desired) > self.cfg['velocity_epsilon']
        # 零指令后机身仍在减速，脚步必须跟随过滤速度，不能先锁死所有支撑点。
        capturing = self.capture_stop(requested)
        moving = requested or abs(speed) > self.cfg['velocity_epsilon'] or capturing
        if self.state == 'standing' and moving:
            self.state = 'starting'
        if self.state == 'standing':
            self.shift += np.clip(-self.shift, -self.cfg['crawl']['shift_rate']*dt,
                                  self.cfg['crawl']['shift_rate']*dt)
            return self.feet.copy()
        self.state = ('walking' if abs(speed-desired) < self.cfg['velocity_epsilon'] else 'starting') if requested else 'stopping'
        scheduled, duration = self.schedule(dt, moving, position, actual_feet)
        for leg in range(4):
            # 正向停车不为空踩、后收再新增摆腿；已经抬起的脚仍走完连续轨迹。
            forward_target = self.landing(leg, position, speed, measured_speed) if self.forward_stop else None
            advance = (float((forward_target-actual_feet[leg])@self.heading[:, 0])
                       if forward_target is not None else 1.)
            if moving and advance > 0. and scheduled[leg] and not self.scheduled[leg] and not self.active[leg]:
                self.active[leg] = True
                self.has_swung[leg] = True
                self.capture_active[leg] = self.capture[leg] and abs(speed) <= self.cfg['velocity_epsilon']
                self.starts[leg] = actual_feet[leg]
                self.ends[leg] = forward_target if forward_target is not None else self.landing(leg, position, speed, measured_speed)
                # 在完整地形落脚计算后处理，保留纵向以外的落脚坐标与在途轨迹连续性。
                if self.kind == 'trot' and not requested:
                    retreat = min(float((self.ends[leg]-self.starts[leg])@self.heading[:, 0]), 0.)
                    scale = 0. if self.forward_stop else self.stop_retraction_scale
                    self.ends[leg] -= self.heading[:, 0]*retreat*(1.-scale)
                self.lifted[leg], self.durations[leg] = now, duration
            if self.active[leg]:
                phase = float(np.clip((now-self.lifted[leg])/self.durations[leg], 0, 1))
                self.feet[leg] = self.starts[leg]+smooth(phase)*(self.ends[leg]-self.starts[leg])
                self.feet[leg, 2] += self.cfg['lift_height']*64*phase**3*(1-phase)**3
                if phase >= 1:
                    self.active[leg] = False
                    if self.capture_active[leg]:
                        self.capture[leg] = self.capture_active[leg] = False
        self.scheduled = scheduled
        if not moving and abs(speed) <= self.cfg['velocity_epsilon'] and not np.any(self.active):
            self.state = 'standing'
            self.phase = 1-self.cfg['trot']['duty_factor'] if self.kind == 'trot' else 0.0
            self.scheduled[:] = False
        return self.feet.copy()
