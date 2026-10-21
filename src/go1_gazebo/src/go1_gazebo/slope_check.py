"""从坡前起立、进入坡面、爬坡、到顶部停稳，复用阶段六任务规则。"""
import argparse
import json
from pathlib import Path
from typing import Any

import numpy as np

import rclpy
from rclpy.utilities import remove_ros_args
from std_msgs.msg import String

from go1_gazebo.locomotion_check import LocomotionCheck
from go1_gazebo.slope_core import settings_slope
from go1_gazebo.slope_metrics import motion_metrics
from go1_gazebo.task_rules import TaskJudge


class SlopeCheck(LocomotionCheck):
    def __init__(self, bundle: Path) -> None:
        super().__init__()
        self.data = json.loads((bundle/'manifest.json').read_text())
        self.walking, self.slope_tuning = settings_slope()
        self.judge = TaskJudge(self.data)

    def on_telemetry(self, message: String) -> None:
        super().on_telemetry(message)
        try:
            r = self.latest
            if 'terrain_scene' in r:
                # 控制器遥测已由实际 odometry/IMU/关节构成，判定不使用期望位置代替真值。
                self.judge.update(dict(time=r['time'], position=r['position'], velocity=r['velocity'],
                    tilt=r['tilt'], age=r['age'], mode=r['mode'], contacts=r['contacts'], motion_state=r['motion_state']))
        except (ValueError, KeyError, TypeError) as exc:
            self.judge.fail('invalid_feedback')
            self.get_logger().error(f'斜坡任务记录异常：{exc}')

    def run(self) -> dict[str, Any]:
        c = self.slope_tuning['test']
        self.wait(lambda: self.latest.get('motion_state') == 'standing', self.tuning['test']['ready_timeout'])
        self.require_free_effort_model()
        self.collect(self.walking['test']['settle_seconds'], 'initial_stand')
        self.select(True)
        self.phase = 'slope_travel'
        index = len(self.rows)
        self.velocity = c['velocity']
        # 高速测试按同一加速度提前制动，不能仍沿用低速的固定 5 cm。
        brake = max(c['brake_distance'], c['velocity']**2/(2*self.walking['acceleration']))
        goal = self.data['finish'][0]-brake
        self.wait(lambda: self.latest['position'][0] >= goal or self.judge.done, c['timeout'])
        if self.judge.state == 'failed':
            raise RuntimeError(f'统一任务失败：{self.judge.reason}')
        travel = self.rows[index:]
        stop = self.stop('top_stop')
        measurements = motion_metrics(travel, self.data, c['velocity'], c)
        limits = np.tile(self.tuning['effort_limits'], 4)
        checks = self.assess(measurements)
        checks.update(free_effort_model=True, task_passed=self.judge.state == 'passed',
            top_stop=self.stopped(stop), output_limits=bool(np.all(np.max(np.abs([r['effort'] for r in self.rows]), axis=0) <= limits+1e-8)),
            continuous_feedback=bool(max(np.diff([r['time'] for r in self.rows])) < self.tuning['test']['maximum_sample_gap']))
        return dict(passed=all(checks.values()), checks=checks, task=self.judge.result(),
                    travel=measurements, stop=stop, manifest=self.data, tuning=self.slope_tuning)

    def assess(self, m: dict[str, Any]) -> dict[str, bool]:
        c = self.slope_tuning['test']
        ramp = next((s for s in self.data['segments'] if s['name'] == 'ramp'), None)
        xs = [r['position'][0] for r in self.rows if r['phase'] == 'slope_travel']
        checks = dict(terrain_crossed=ramp is None or min(xs) < ramp['x0'] and max(xs) > ramp['x1'],
            attitude=m['maximum_tilt'] < c['maximum_tilt'] and m['maximum_roll'] < c['maximum_roll']
                and m['maximum_pitch_error'] < c['maximum_pitch_error'],
            height=m['minimum_clearance'] > c['minimum_body_clearance'] and m['maximum_height_error'] < c['maximum_height_error'],
            route=m['lateral_error'] < c['maximum_lateral_error'], speed=m['tracking_speed_rmse'] < c['maximum_speed_rmse'],
            swing_clearance=min(m['swing_clearance']) > c['minimum_swing_clearance'],
            stance_slip=m['slip']['windows'] > 0 and m['slip']['maximum'] < c['maximum_stance_slip']
                and m['slip']['p95'] < c['maximum_p95_stance_slip'] and m['slip']['slip_fraction'] <= c['maximum_slip_fraction'])
        return {name: bool(value) for name, value in checks.items()}


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument('--bundle', type=Path, required=True)
    args = parser.parse_args(remove_ros_args()[1:])
    if (args.bundle/'results.json').exists():
        raise ValueError('请使用新结果目录')
    rclpy.init()
    node = SlopeCheck(args.bundle)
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
        (args.bundle/'results.json').write_text(json.dumps(result, indent=2, allow_nan=False)+'\n')
        node.get_logger().info(f'斜坡验收：{result.get("checks", result.get("error"))}')
        node.destroy_node()
        rclpy.shutdown()
    if not result['passed']:
        raise SystemExit(1)
