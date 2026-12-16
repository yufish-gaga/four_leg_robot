"""组合路线的纯状态机：已知边界、四足稳定门控与单调阶段推进。"""
from pathlib import Path
from typing import Any

from ament_index_python.packages import get_package_share_directory
import numpy as np
import yaml

from go1_gazebo.kinematics import Vector


def settings_combined() -> dict[str, Any]:
    cfg = yaml.safe_load((Path(get_package_share_directory('go1_gazebo'))/'config/combined.yaml').read_text())
    flags = ('entry_forward_stop',)
    if any(not isinstance(cfg['route'][key], bool) for key in flags):
        raise ValueError('入阶正向停车开关必须为布尔值')
    for section in cfg.values():
        values = [v for key, v in section.items() if key not in flags]
        if any(not isinstance(v, (int, float)) or isinstance(v, bool) or not np.isfinite(v) or v <= 0 for v in values):
            raise ValueError('组合路线参数必须为正有限数值')
    if cfg['route']['entry_stop_retraction_scale'] > 1:
        raise ValueError('入阶后收比例必须位于 (0,1]')
    # 防止路线写入更高速度，验收请求却仍被旧值钳住，造成未实际覆盖的提速结论。
    speeds = ('flat_velocity', 'platform_velocity', 'slope_velocity', 'stairs_velocity')
    if cfg['test']['velocity'] < max(cfg['route'][key] for key in speeds):
        raise ValueError('组合验收速度请求必须覆盖各区域配置速度')
    return cfg


def region(data: dict[str, Any], x: float) -> str:
    for segment in reversed(data['segments']):
        if segment['x0'] <= x <= segment['x1']:
            return segment['name']
    return 'outside'


class CombinedRoute:
    def __init__(self, data: dict[str, Any], cfg: dict[str, Any], walking: dict[str, Any]) -> None:
        self.cfg, self.data = cfg, data
        # 制动包络直接复用控制器的加速度，不另设经验制动距离。
        self.acceleration = walking['acceleration']
        self.period = walking['trot']['period']
        self.finish_velocity = cfg['flat_velocity']
        self.ramp = next(s for s in data['segments'] if s['name'] == 'ramp')
        self.steps = [s for s in data['segments'] if s['name'].startswith('step_')]
        if self.steps[0]['x0']-self.ramp['x1'] < cfg['switch_from_ramp_end']+cfg['switch_to_stair_clearance']:
            raise ValueError('中间平台不足以完成安全减速和步态交接')
        self.stage, self.entered = 'ready', 0.
        self.stable_since: float | None = None
        self.events: list[dict[str, Any]] = []

    def change(self, stage: str, now: float, position: Vector) -> None:
        self.events.append(dict(time=now, previous=self.stage, stage=stage, position=position.tolist()))
        self.stage, self.entered, self.stable_since = stage, now, None

    def moving_stage(self, now: float, position: Vector, feet: Vector) -> None:
        x, c = position[0], self.cfg
        if self.stage == 'flat' and x >= self.ramp['x0']-c['slope_entry_lead']:
            self.change('slope', now, position)
        elif self.stage == 'slope' and x >= self.ramp['x1']+c['platform_entry_offset']:
            self.change('platform', now, position)
        elif self.stage == 'platform' and x >= self.ramp['x1']+c['switch_from_ramp_end']:
            self.change('transfer_brake', now, position)
        elif self.stage == 'crawl' and x >= self.steps[0]['x0']:
            self.change('stairs', now, position)
        elif (self.stage == 'stairs' and x >= self.steps[-1]['x1']+c['platform_entry_offset']
              and np.min(feet[:, 0]) > self.steps[-1]['x1']+c['flat_foot_margin']):
            self.change('exit_brake', now, position)
        elif self.stage == 'finish' and x >= self.data['finish'][0]-c['goal_brake_distance']:
            self.change('goal_brake', now, position)

    def moving_speed(self, position: Vector) -> float:
        c = self.cfg
        # 平台与坡面分别限速；停步整理足型完成后才允许切到台阶。
        speed = (c['stairs_velocity'] if self.stage in ('crawl', 'stairs') else
                 c['slope_velocity'] if self.stage == 'slope' else
                 c['platform_velocity'] if self.stage == 'platform' else c['flat_velocity'])
        # 首阶前必须反复建立三足支撑；提前限制实际接近速度，避免等支撑时冲过再拉回。
        if self.stage == 'crawl':
            speed = min(speed, c['entry_crawl_velocity'])
        if self.stage == 'flat':
            distance = max(self.ramp['x0']-c['slope_entry_lead']-position[0], 0.)
            speed = min(speed, float(np.sqrt(c['slope_velocity']**2+2*self.acceleration*distance)))
        if self.stage == 'finish':
            # 出阶后按剩余终点距离恢复高速，同时保留同一制动加速度。
            distance = max(self.data['finish'][0]-c['goal_brake_distance']-position[0], 0.)
            speed = min(speed, self.finish_velocity, float(np.sqrt(2*self.acceleration*distance)))
        return speed

    def finish_handoff(self, now: float, position: Vector, speed: float = 0.) -> tuple[float, str]:
        # 终点仍保留制动距离和完整一步预算；已有前进速度可用于起步。
        distance = max(self.data['finish'][0]-self.cfg['goal_brake_distance']-position[0], 0.)
        at = self.acceleration*self.period
        self.finish_velocity = min(self.cfg['flat_velocity'],
            (np.sqrt(at*at+4*self.acceleration*distance+2*speed**2)-at)/2)
        self.change('finish', now, position)
        return self.finish_velocity, 'trot'

    def exit_platform_ready(self, feet: Vector) -> bool:
        return bool(np.min(feet[:, 0]) > self.steps[-1]['x1']+self.cfg['flat_foot_margin'])

    def update(self, now: float, position: Vector, velocity: Vector, contacts: Vector,
               feet: Vector, quiet_gait: bool, enabled: bool, *,
               rolling_exit_speed: float | None = None) -> tuple[float, str | None]:
        self.moving_stage(now, position, feet)
        c = self.cfg
        if self.stage not in ('ready', 'transfer_brake', 'exit_brake', 'goal_brake', 'finished'):
            return self.moving_speed(position), None
        # 末腿交接完成后，可用当前低速切换；任何条件缺失均继续原制动交接。
        if (self.stage == 'exit_brake' and enabled and rolling_exit_speed is not None
                and 0. < rolling_exit_speed <= c['stairs_velocity']
                and np.all(contacts) and self.exit_platform_ready(feet)
                and np.linalg.norm(velocity) <= c['exit_handoff_max_speed']):
            return self.finish_handoff(now, position, rolling_exit_speed)
        stable = quiet_gait and np.all(contacts) and np.linalg.norm(velocity) < c['stable_velocity']
        if self.stage == 'transfer_brake':
            stable = stable and np.min(feet[:, 0]) > self.ramp['x1']+c['flat_foot_margin']
            stable = stable and np.max(feet[:, 0]) < self.steps[0]['x0']-c['flat_foot_margin']
            if now-self.entered > c['transfer_timeout']:
                raise ValueError('combined_transfer_timeout')
        if self.stage == 'exit_brake':
            stable = stable and self.exit_platform_ready(feet)
            if now-self.entered > c['transfer_timeout']:
                raise ValueError('combined_exit_timeout')
        self.stable_since = (self.stable_since if self.stable_since is not None else now) if stable else None
        if self.stable_since is not None and now-self.stable_since >= c['stable_seconds']:
            if self.stage == 'ready' and enabled:
                self.change('flat', now, position)
                return c['flat_velocity'], 'trot'
            if self.stage == 'transfer_brake' and enabled:
                self.change('crawl', now, position)
                return c['stairs_velocity'], 'crawl'
            if self.stage == 'exit_brake' and enabled:
                return self.finish_handoff(now, position)
            if self.stage == 'goal_brake':
                self.change('finished', now, position)
        return 0., None
