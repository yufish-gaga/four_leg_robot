"""统一任务规则，输入为世界系真值；只判定任务，不改变步态控制器。"""
import math
from typing import Any

from go1_gazebo.terrain_config import height, inside


class TaskJudge:
    def __init__(self, data: dict[str, Any]) -> None:
        self.data, self.rules = data, data['config']['rules']
        self.state, self.reason = 'waiting', ''
        self.start_time: float | None = None
        self.last_time: float | None = None
        self.hold_time: float | None = None
        self.hold_position: list[float] = []
        self.end_time: float | None = None

    @property
    def done(self) -> bool:
        return self.state in ('passed', 'failed')

    def fail(self, reason: str, now: float | None = None) -> None:
        # 首个终态锁存，后续消息不能把失败改成成功。
        if not self.done:
            self.state, self.reason, self.end_time = 'failed', reason, now

    def zone(self, position: list[float], center: list[float], half: float) -> bool:
        return (abs(position[0]-center[0]) <= half
                and abs(position[1]-center[1]) <= self.rules['zone_half_width'])

    def update(self, sample: dict[str, Any]) -> dict[str, Any]:
        if self.done:
            return self.result()
        now, p, velocity, tilt = (sample[k] for k in ('time', 'position', 'velocity', 'tilt'))
        contacts = sample['contacts']
        values = [now, *p, *velocity, *contacts, tilt, sample['age']]
        if (len(p) != 3 or len(velocity) != 3 or len(contacts) != 4
                or not all(math.isfinite(v) for v in values) or not all(c in (0, 1) for c in contacts)):
            self.fail('invalid_feedback')
        elif self.last_time is not None and now < self.last_time:
            self.fail('clock_rewind', now)
        elif sample['age'] < 0 or sample['age'] > self.rules['feedback_timeout']:
            self.fail('stale_feedback', now)
        elif sample['mode'] == 'protected':
            self.fail('controller_protected', now)
        elif self.state == 'waiting':
            if sample['mode'] == 'standing' and self.zone(p, self.data['start'], self.rules['start_half_length']):
                self.state, self.start_time = 'running', now
        else:
            self.check_running(now, p, velocity, tilt, sample)
        self.last_time = now
        return self.result()

    def check_running(self, now: float, p: list[float], velocity: list[float], tilt: float,
                      sample: dict[str, Any]) -> None:
        # 失败优先于终点；越界先判，避免对地形外的高度作错误外推。
        r = self.rules
        # 中间缺少观测不能累计为连续停稳；任务总时限仍按仿真时间计。
        if self.last_time is not None and now-self.last_time > r['feedback_timeout']:
            self.hold_time = None
        if not inside(p, self.data['bounds']):
            self.fail('out_of_bounds', now)
        elif tilt >= r['maximum_tilt'] or p[2]-height(self.data, p[0]) <= r['minimum_body_clearance']:
            self.fail('fallen', now)
        elif now-self.start_time >= r['timeout']:
            self.fail('timeout', now)
        elif (self.zone(p, self.data['finish'], r['goal_half_length'])
                and math.dist(velocity, [0., 0., 0.]) <= r['maximum_stop_speed']
                and tilt <= r['goal_maximum_tilt'] and sum(sample['contacts']) >= r['goal_minimum_contacts']
                and sample['motion_state'] == 'standing'):
            if self.hold_time is None or math.dist(p[:2], self.hold_position) > r['maximum_stop_drift']:
                self.hold_time, self.hold_position = now, p[:2]
            if now-self.hold_time >= r['goal_hold']:
                self.state, self.reason, self.end_time = 'passed', 'goal_stable', now
        else:
            self.hold_time = None

    def result(self) -> dict[str, Any]:
        return dict(passed=self.state == 'passed', state=self.state, reason=self.reason,
                    start_time=self.start_time, end_time=self.end_time, goal_hold_start=self.hold_time)
