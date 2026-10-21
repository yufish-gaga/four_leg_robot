"""阶段 5 验收：先爬行，再对角步态前进五米，检查停稳与速度指令超时。"""
import argparse
import json
from pathlib import Path
from typing import Any, Callable

import numpy as np

import rclpy
from rclpy.utilities import remove_ros_args
from geometry_msgs.msg import Twist
from std_srvs.srv import SetBool

from go1_gazebo.locomotion_core import settings
from go1_gazebo.model import official_robot
from go1_gazebo.standing_check import StandingCheck


class LocomotionCheck(StandingCheck):
    def __init__(self) -> None:
        super().__init__()
        self.walking = settings()
        self.radii = np.array([float(official_robot().find(
            f"link[@name='{leg}_foot']/collision/geometry/sphere").get('radius')) for leg in self.cfg['legs']])
        self.velocity = 0.0
        self.publish_commands = True
        self.velocity_publisher = self.create_publisher(Twist, 'cmd_vel', 1)
        self.create_timer(self.walking['test']['command_period'], self.send_velocity)

    def send_velocity(self) -> None:
        if self.publish_commands:
            message = Twist()
            message.linear.x = self.velocity
            self.velocity_publisher.publish(message)

    def wait(self, predicate: Callable[[], bool], timeout: float) -> None:
        super().wait(lambda: predicate() or self.latest.get('mode') == 'protected', timeout)
        if self.latest.get('mode') == 'protected':
            raise RuntimeError(f'运动保护：{self.latest.get("reason")}')

    def select(self, trot: bool) -> None:
        client = self.create_client(SetBool, 'walk/select_trot')
        timeout = self.tuning['test']['ready_timeout']
        if not client.wait_for_service(timeout_sec=timeout):
            raise TimeoutError('步态选择服务未就绪')
        future = client.call_async(SetBool.Request(data=trot))
        self.wait(future.done, timeout)
        self.destroy_client(client)
        if not future.result().success:
            raise ValueError(future.result().message)

    def speed_measurements(self, rows: list[dict[str, Any]]) -> dict[str, Any]:
        speeds = np.array([row['velocity'][0] for row in rows])
        reference = np.array([row['filtered_velocity'] for row in rows])
        steady = np.abs(reference-self.velocity) < self.walking['velocity_epsilon']
        # 旧命令误差继续保留；验收同时检查过滤参考跟踪和稳速误差，不能把未加速当作平滑。
        return dict(tracking_speed_rmse=float(np.sqrt(np.mean((speeds-reference)**2))),
            steady_speed_rmse=(float(np.sqrt(np.mean((speeds[steady]-self.velocity)**2)))
                               if np.any(steady) else None),
            steady_samples=int(np.sum(steady)))

    def travel(self, kind: str) -> tuple[list[dict[str, Any]], dict[str, Any]]:
        c = self.walking['test']
        self.phase = kind
        self.select(kind == 'trot')
        start = np.array(self.latest['position'])
        index = len(self.rows)
        self.velocity = c[kind+'_velocity']
        self.events.append(dict(event=kind+'_start', time=self.latest['time'], position=start.tolist()))
        self.wait(lambda: self.latest['position'][0]-start[0] >= c[kind+'_distance'], c[kind+'_timeout'])
        rows = self.rows[index:]
        positions = np.array([row['position'] for row in rows])
        speeds = np.array([row['velocity'][0] for row in rows])
        planned = np.array([row['planned_contacts'] for row in rows])
        actual = np.array([row['contacts'] for row in rows], dtype=int)
        foot_heights = np.array([row['actual_feet'] for row in rows])[:, :, 2]-self.radii
        clearance = np.max(np.where(planned == 0, np.maximum(foot_heights, 0), 0), axis=0)
        diagonal = np.all(actual == [1, 0, 0, 1], axis=1) | np.all(actual == [0, 1, 1, 0], axis=1)
        result = dict(distance=float(positions[-1, 0]-start[0]),
            seconds=rows[-1]['time']-rows[0]['time'], maximum_tilt=max(row['tilt'] for row in rows),
            minimum_height=float(np.min(positions[:, 2])),
            lateral_error=float(np.max(np.abs(positions[:, 1]-start[1]))),
            speed_rmse=float(np.sqrt(np.mean((speeds-self.velocity)**2))),
            mean_speed_error=float(abs(np.mean(speeds)-self.velocity)),
            contact_agreement=float(np.mean(planned == actual)),
            diagonal_fraction=float(np.mean(diagonal)),
            swing_observations=np.sum((actual == 0) & (planned == 0), axis=0).tolist(),
            swing_clearance=clearance.tolist(),
            motion_states=sorted({row['motion_state'] for row in rows}))
        result.update(self.speed_measurements(rows))
        self.events.append(dict(event=kind+'_end', time=self.latest['time'], position=positions[-1].tolist()))
        return rows, result

    def stop(self, phase: str) -> dict[str, Any]:
        c = self.walking['test']
        self.phase = phase+'_deceleration'
        started = self.latest['time']
        index = len(self.rows)
        self.velocity = 0.0
        self.wait(lambda: self.latest.get('motion_state') == 'standing', c['stop_timeout'])
        latency = self.latest['time']-started
        transitions = sorted({row['motion_state'] for row in self.rows[index:]})
        self.collect(c['settle_seconds'], phase+'_settle')
        rows = self.collect(c['stop_seconds'], phase)
        positions = np.array([row['position'] for row in rows])
        return dict(latency=latency, transitions=transitions, seconds=rows[-1]['time']-rows[0]['time'],
            drift=float(np.max(np.linalg.norm(positions[:, :2]-positions[0, :2], axis=1))),
            maximum_speed=max(float(np.linalg.norm(row['velocity'])) for row in rows),
            four_contact_fraction=float(np.mean([sum(row['contacts']) == 4 for row in rows])),
            motion_states=sorted({row['motion_state'] for row in rows}))

    def stopped(self, values: dict[str, Any]) -> bool:
        c = self.walking['test']
        return (values['drift'] < c['maximum_stop_drift'] and values['maximum_speed'] < c['maximum_stopped_speed']
                and values['four_contact_fraction'] >= c['minimum_stop_contacts']
                and values['motion_states'] == ['standing'])

    def valid_walk(self, values: dict[str, Any], crawl: bool = False) -> bool:
        c = self.walking['test']
        return (values['maximum_tilt'] < c['maximum_tilt'] and values['minimum_height'] > c['minimum_height']
                and values['lateral_error'] < c['maximum_lateral_error']
                and (values['mean_speed_error'] < c['maximum_crawl_mean_speed_error'] if crawl
                     else (values['tracking_speed_rmse'] < c['maximum_speed_error']
                           and values['steady_speed_rmse'] is not None
                           and values['steady_speed_rmse'] < c['maximum_speed_error']
                           and values['mean_speed_error'] < c['maximum_speed_error']))
                and values['contact_agreement'] >= c['minimum_contact_agreement']
                and min(values['swing_clearance']) > c['minimum_swing_clearance']
                and min(values['swing_observations']) >= c['minimum_swing_observations'])

    def run(self) -> dict[str, Any]:
        c = self.walking['test']
        self.wait(lambda: self.latest.get('motion_state') == 'standing', self.tuning['test']['ready_timeout'])
        self.require_free_effort_model()
        self.collect(c['settle_seconds'], 'initial_stand')
        _, crawl = self.travel('crawl')
        crawl_stop = self.stop('crawl_stop')
        self.get_logger().info(f'爬行及停止完成：{crawl}; {crawl_stop}')
        _, trot = self.travel('trot')
        trot_stop = self.stop('trot_stop')
        self.get_logger().info(f'对角步态及停止完成：{trot}; {trot_stop}')
        self.phase = 'restart'
        self.velocity = c['restart_velocity']
        restarted = self.collect(c['restart_seconds'], 'restart')
        restart_distance = restarted[-1]['position'][0]-restarted[0]['position'][0]
        self.phase = 'command_timeout'
        self.publish_commands = False
        timeout_started = self.latest['time']
        self.wait(lambda: self.latest.get('motion_state') == 'standing', c['stop_timeout'])
        timeout_elapsed = self.latest['time']-timeout_started
        timeout_stop = self.stop('timeout_stop')
        self.publish_commands = True
        result = dict(crawl=crawl, crawl_stop=crawl_stop, trot=trot, trot_stop=trot_stop,
            timeout_stop=timeout_stop, restart_distance=restart_distance,
            timeout_elapsed=timeout_elapsed, events=self.events, configuration=self.walking)
        checks = self.assess(result)
        return dict(result, passed=all(checks.values()), checks=checks)

    def assess(self, result: dict[str, Any]) -> dict[str, bool]:
        c = self.walking['test']
        crawl, trot = result['crawl'], result['trot']
        efforts = np.array([row['effort'] for row in self.rows])
        limits = np.tile(self.tuning['effort_limits'], 4)
        checks = dict(free_effort_model=True, crawl=self.valid_walk(crawl, True), crawl_stop=self.stopped(result['crawl_stop']),
            trot=self.valid_walk(trot), five_metres=trot['distance'] >= c['trot_distance'],
            diagonal_contacts=trot['diagonal_fraction'] >= c['minimum_diagonal_fraction'],
            trot_stop=self.stopped(result['trot_stop']), command_timeout=self.stopped(result['timeout_stop']),
            restarted=result['restart_distance'] > c['minimum_restart_distance'],
            output_limits=bool(np.all(np.max(np.abs(efforts), axis=0) <= limits+1e-8)),
            continuous_feedback=max(np.diff([row['time'] for row in self.rows])) < self.tuning['test']['maximum_sample_gap'])
        # 数值比较可能产生 np.bool_，在结果边界统一为 JSON 可写的 Python bool。
        return {name: bool(value) for name, value in checks.items()}


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args(remove_ros_args()[1:])
    args.output.mkdir(parents=True, exist_ok=True)
    rclpy.init()
    node = LocomotionCheck()
    result: dict[str, Any] = {'passed': False}
    try:
        result = node.run()
    except (ValueError, RuntimeError, TimeoutError) as exc:
        node.get_logger().error(str(exc))
        result.update(error=str(exc), events=node.events)
    finally:
        node.velocity = 0.0
        node.publish_commands = True
        node.send_velocity()
        node.save_csv(args.output)
        (args.output/'results.json').write_text(json.dumps(result, indent=2, allow_nan=False)+'\n')
        node.destroy_node()
        rclpy.shutdown()
    if not result['passed']:
        raise SystemExit(1)
