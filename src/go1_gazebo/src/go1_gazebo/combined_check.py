"""一个恒定启动速度请求，控制器自动完成全部地形、切换和终点停止。"""
import argparse
import json
from pathlib import Path
from typing import Any

import numpy as np

import rclpy
from rclpy.utilities import remove_ros_args

from go1_gazebo.combined_metrics import assess, region_metrics
from go1_gazebo.combined_route import settings_combined
from go1_gazebo.locomotion_check import LocomotionCheck
from go1_gazebo.slope_check import SlopeCheck
from go1_gazebo.slope_core import settings_slope
from go1_gazebo.stairs_core import settings_stairs
from go1_gazebo.task_rules import TaskJudge


class CombinedCheck(SlopeCheck):
    def __init__(self, bundle: Path) -> None:
        LocomotionCheck.__init__(self)
        self.data = json.loads((bundle/'manifest.json').read_text())
        self.combined_tuning = settings_combined()
        # 验收读取与组合控制器相同的场景档位，原几何及支撑门限保持原值。
        _, self.stairs_tuning = settings_stairs('combined_stairs.yaml')
        _, self.slope_tuning = settings_slope()
        self.judge = TaskJudge(self.data)

    def run(self) -> dict[str, Any]:
        self.wait(lambda: self.latest.get('motion_state') == 'standing', self.tuning['test']['ready_timeout'])
        self.require_free_effort_model()
        self.collect(self.walking['test']['settle_seconds'], 'initial_stand')
        self.phase = 'combined_travel'
        index = len(self.rows)
        self.velocity = self.combined_tuning['test']['velocity']
        # 全程不调用步态选择、复位、移动模型或中间停车服务。
        self.wait(lambda: self.judge.done, self.combined_tuning['test']['timeout'])
        if self.judge.state != 'passed':
            raise RuntimeError(f'组合任务失败：{self.judge.reason}，区域 {self.latest.get("terrain_region")} / {self.latest.get("route_stage")}')
        rows = self.rows[index:]
        checks, measurements = assess(rows, self.data, self.combined_tuning, self.stairs_tuning, self.slope_tuning)
        target_rate = float(np.max(np.abs(np.diff([r['target'] for r in rows], axis=0)/np.diff([r['time'] for r in rows])[:, None])))
        checks['joint_reference_rate'] = target_rate <= self.walking['joint_target_speed']+1e-8
        measurements['maximum_joint_target_rate'] = target_rate
        hold = [r for r in rows if r['time'] >= self.judge.hold_time]
        limits = np.tile(self.tuning['effort_limits'], 4)
        stop = dict(seconds=hold[-1]['time']-hold[0]['time'],
            maximum_speed=max(float(np.linalg.norm(r['velocity'])) for r in hold),
            drift=max(float(np.linalg.norm(np.array(r['position'][:2])-hold[0]['position'][:2])) for r in hold),
            four_contact_fraction=float(np.mean([sum(r['contacts']) == 4 for r in hold])))
        checks.update(free_effort_model=True, task_passed=True,
            output_limits=bool(np.all(np.max(np.abs([r['effort'] for r in self.rows]), axis=0) <= limits+1e-8)),
            goal_hold=stop['seconds'] >= self.data['config']['rules']['goal_hold'])
        return dict(passed=all(checks.values()), checks=checks, task=self.judge.result(),
            measurements=measurements, stop=stop, manifest=self.data, tuning=self.combined_tuning)


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument('--bundle', type=Path, required=True)
    args = parser.parse_args(remove_ros_args()[1:])
    if (args.bundle/'results.json').exists():
        raise ValueError('请使用新结果目录')
    rclpy.init()
    node = CombinedCheck(args.bundle)
    result: dict[str, Any] = dict(passed=False)
    try:
        result = node.run()
    except (ValueError, RuntimeError, TimeoutError) as exc:
        node.get_logger().error(str(exc))
        node.judge.fail('check_aborted', node.latest.get('time'))
        result.update(error=str(exc), task=node.judge.result(), manifest=node.data,
            failure_region=node.latest.get('terrain_region'), failure_stage=node.latest.get('route_stage'),
            regions=region_metrics(node.rows, node.data))
    finally:
        node.velocity = 0.
        node.send_velocity()
        node.save_csv(args.bundle)
        result['last_feedback'] = node.latest
        (args.bundle/'results.json').write_text(json.dumps(result, indent=2, allow_nan=False)+'\n')
        node.get_logger().info(f'组合验收：{result.get("checks", result.get("error"))}')
        node.destroy_node()
        rclpy.shutdown()
    if not result['passed']:
        raise SystemExit(1)
