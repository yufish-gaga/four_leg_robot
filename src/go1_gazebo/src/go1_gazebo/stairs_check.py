"""连续台阶验收：真实落脚、全身 COM 支撑余量、碰撞与顶部停稳。"""
import argparse
import json
from pathlib import Path
from typing import Any

import numpy as np

import rclpy
from rclpy.utilities import remove_ros_args

from go1_gazebo.gait import triangle_margin
from go1_gazebo.locomotion_check import LocomotionCheck
from go1_gazebo.slope_check import SlopeCheck
from go1_gazebo.stairs_core import settings_stairs
from go1_gazebo.task_rules import TaskJudge
from go1_gazebo.terrain_config import height


def stair_metrics(rows: list[dict[str, Any]], data: dict[str, Any]) -> dict[str, Any]:
    events = {}
    for row in rows:
        if row['event_id']:
            events[row['event_id']] = json.loads(row['stair_event'])
    lifts = [e for e in events.values() if e['kind'] == 'lift']
    landings = [e for e in events.values() if e['kind'] == 'touchdown']
    margin, edges, errors, riser_clearances = [], [], [], []
    radius = data['config']['robot']['foot_radius']
    for row in rows:
        active = np.flatnonzero(np.array(row['planned_contacts']) == 0)
        if len(active) == 1:
            vertices = np.delete(np.array(row['actual_feet'])[:, :2], active[0], axis=0)
            margin.append(triangle_margin(np.array(row['com'])[:2], vertices))
            foot = row['actual_feet'][active[0]]
            for segment in data['segments']:
                if segment['name'].startswith('step_') and abs(foot[0]-segment['x0']) < radius:
                    riser_clearances.append(foot[2]-radius-segment['z0'])
    visits = [set() for _ in range(4)]
    for event in landings:
        x, _, z = event['actual']
        segment = next(s for s in reversed(data['segments']) if s['x0'] <= x <= s['x1'])
        edges.append(min(x-segment['x0'], segment['x1']-x)-data['config']['robot']['foot_radius'])
        errors.append(float(np.linalg.norm(np.array(event['actual'])-event['target'])))
        if segment['name'].startswith('step_'):
            visits[event['leg']].add(segment['name'])
    return dict(lifts=len(lifts), touchdowns=len(landings), events=list(events.values()),
        minimum_riser_clearance=min(riser_clearances, default=-1.),
        minimum_lift_margin=min((e['margin'] for e in lifts), default=-1.),
        minimum_swing_margin=min(margin, default=-1.),
        minimum_edge_clearance=min(edges, default=-1.), maximum_landing_error=max(errors, default=1.),
        tread_visits=[sorted(v) for v in visits], collision_count=max(r['collision_count'] for r in rows),
        maximum_tilt=max(r['tilt'] for r in rows), maximum_roll=max(abs(r['angles'][0]) for r in rows),
        maximum_height_error=max(abs(r['position'][2]-r['height_reference']) for r in rows),
        minimum_body_clearance=min(r['position'][2]-height(data, r['position'][0]) for r in rows),
        maximum_lateral_error=max(abs(r['position'][1]) for r in rows),
        initial_height=rows[0]['position'][2], final_height=rows[-1]['position'][2],
        seconds=rows[-1]['time']-rows[0]['time'])


class StairsCheck(SlopeCheck):
    def __init__(self, bundle: Path) -> None:
        LocomotionCheck.__init__(self)
        self.data = json.loads((bundle/'manifest.json').read_text())
        self.walking, self.stairs_tuning = settings_stairs()
        self.judge = TaskJudge(self.data)

    def run(self) -> dict[str, Any]:
        c = self.stairs_tuning['test']
        self.wait(lambda: self.latest.get('motion_state') == 'standing', self.tuning['test']['ready_timeout'])
        self.require_free_effort_model()
        self.collect(self.walking['test']['settle_seconds'], 'initial_stand')
        self.select(False)
        self.phase = 'stairs_travel'
        index = len(self.rows)
        self.velocity = c['velocity']
        self.wait(lambda: self.latest['position'][0] >= self.data['finish'][0]-c['brake_distance'] or self.judge.done, c['timeout'])
        if self.judge.state == 'failed':
            raise RuntimeError('统一台阶任务失败：'+self.judge.reason)
        stop = self.stop('top_stop')
        m = stair_metrics(self.rows[index:], self.data)
        expected = {s['name'] for s in self.data['segments'] if s['name'].startswith('step_')}
        limits = np.tile(self.tuning['effort_limits'], 4)
        checks = dict(free_effort_model=True, task_passed=self.judge.state == 'passed', top_stop=self.stopped(stop),
            all_legs_all_treads=all(set(v) == expected for v in m['tread_visits']),
            confirmed_landings=m['lifts'] == m['touchdowns'] and m['lifts'] > 0,
            lift_com=m['minimum_lift_margin'] >= c['minimum_lift_margin'],
            swing_com=m['minimum_swing_margin'] >= c['minimum_swing_margin'],
            foothold_edges=m['minimum_edge_clearance'] >= c['minimum_edge_clearance'],
            landing_error=m['maximum_landing_error'] <= c['maximum_landing_error'],
            collision_free=m['collision_count'] == 0,
            riser_clearance=m['minimum_riser_clearance'] >= c['minimum_riser_clearance'],
            posture=m['maximum_tilt'] < c['maximum_tilt'] and m['maximum_roll'] < c['maximum_roll'],
            body_height=m['maximum_height_error'] < c['maximum_height_error'] and m['minimum_body_clearance'] > c['minimum_body_clearance'],
            route=m['maximum_lateral_error'] < c['maximum_lateral_error'],
            output_limits=bool(np.all(np.max(np.abs([r['effort'] for r in self.rows]), axis=0) <= limits+1e-8)),
            continuous_feedback=max(np.diff([r['time'] for r in self.rows])) < self.tuning['test']['maximum_sample_gap'])
        checks = {k: bool(v) for k, v in checks.items()}
        return dict(passed=all(checks.values()), checks=checks, travel=m, stop=stop,
            task=self.judge.result(), manifest=self.data, tuning=self.stairs_tuning)


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument('--bundle', type=Path, required=True)
    args = parser.parse_args(remove_ros_args()[1:])
    if (args.bundle/'results.json').exists():
        raise ValueError('请使用新结果目录')
    rclpy.init()
    node = StairsCheck(args.bundle)
    result: dict[str, Any] = dict(passed=False)
    try:
        result = node.run()
    except (ValueError, RuntimeError, TimeoutError) as exc:
        node.get_logger().error(str(exc))
        node.judge.fail('check_aborted', node.latest.get('time'))
        result.update(error=str(exc), task=node.judge.result(), manifest=node.data)
    finally:
        node.velocity = 0.
        node.send_velocity()
        node.save_csv(args.bundle)
        result['last_feedback'] = node.latest
        (args.bundle/'results.json').write_text(json.dumps(result, indent=2, allow_nan=False)+'\n')
        node.get_logger().info(f'台阶验收：{result.get("checks", result.get("error"))}')
        node.destroy_node()
        rclpy.shutdown()
    if not result['passed']:
        raise SystemExit(1)
