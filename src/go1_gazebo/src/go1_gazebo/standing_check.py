"""独立阶段 4 验收：30 秒站立、原生外力、保护锁存、安全复位与跌倒拒绝复位。"""
import argparse
import csv
import json
from pathlib import Path
import time
from typing import Any, Callable
import xml.etree.ElementTree as ET

import numpy as np

import rclpy
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.utilities import remove_ros_args
from rcl_interfaces.srv import GetParameters
from lifecycle_msgs.msg import Transition
from lifecycle_msgs.srv import ChangeState
from ros_gz_interfaces.msg import Entity, EntityWrench
from std_msgs.msg import String
from std_srvs.srv import Trigger

from go1_gazebo.model import configuration
from go1_gazebo.standing_core import StandingCore, settings
from go1_gazebo.model import official_robot


class StandingCheck(Node):
    def __init__(self) -> None:
        self.cfg, self.tuning = configuration(), settings()
        super().__init__('standing_check', namespace=self.cfg['namespace'],
                         parameter_overrides=[Parameter('use_sim_time', value=True)])
        self.latest: dict[str, Any] = {}
        self.rows: list[dict[str, Any]] = []
        self.phase = 'startup'
        self.create_subscription(String, 'stand/telemetry', self.on_telemetry, 100)
        self.wrench = self.create_publisher(EntityWrench, 'test/wrench', 1)
        self.clear = self.create_publisher(Entity, 'test/clear_wrench', 1)
        self.entity = Entity(name=self.cfg['model_name'], type=Entity.MODEL)
        self.events: list[dict[str, Any]] = []

    def on_telemetry(self, message: String) -> None:
        try:
            self.latest = json.loads(message.data)
            self.rows.append(dict(self.latest, phase=self.phase))
        except (ValueError, TypeError) as exc:
            self.get_logger().error(f'验收遥测解析失败：{exc}')

    def wait(self, predicate: Callable[[], bool], timeout: float) -> None:
        deadline = time.monotonic()+timeout
        while time.monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=.01)
            if predicate():
                return
        raise TimeoutError(f'{self.phase} 超时；最后状态 {self.latest.get("mode")} / {self.latest.get("reason")}')

    def collect(self, seconds: float, phase: str,
                until: Callable[[], bool] | None = None) -> list[dict[str, Any]]:
        self.phase = phase
        start = self.latest['time']
        index = len(self.rows)
        self.wait(lambda: self.latest['time']-start >= seconds or (until is not None and until()),
                  seconds+self.tuning['test']['ready_timeout'])
        # 包含采集窗口起点，持续时间按仿真时间计算，不按墙钟估算。
        return [dict(self.rows[index-1], phase=phase), *self.rows[index:]]

    def service(self, name: str) -> bool:
        client = self.create_client(Trigger, name)
        timeout = self.tuning['test']['ready_timeout']
        if not client.wait_for_service(timeout_sec=timeout):
            raise TimeoutError(f'服务未就绪：{name}')
        future = client.call_async(Trigger.Request())
        self.wait(future.done, timeout)
        result = future.result()
        self.events.append(dict(time=self.latest['time'], service=name,
                                success=result.success, message=result.message))
        self.destroy_client(client)
        return result.success

    def require_free_effort_model(self) -> None:
        client = self.create_client(GetParameters, 'robot_state_publisher/get_parameters')
        timeout = self.tuning['test']['ready_timeout']
        if not client.wait_for_service(timeout_sec=timeout):
            raise TimeoutError('模型参数服务未就绪')
        future = client.call_async(GetParameters.Request(names=['robot_description']))
        self.wait(future.done, timeout)
        model = ET.fromstring(future.result().values[0].string_value)
        self.destroy_client(client)
        if model.find("joint[@name='test_fixture']") is not None or model.find("link[@name='world']") is not None:
            raise ValueError('阶段 4 不允许机身固定')
        if {c.get('name') for c in model.findall('ros2_control/joint/command_interface')} != {'effort'}:
            raise ValueError('阶段 4 必须使用独占力矩驱动')

    def lifecycle(self, transition: int) -> bool:
        client = self.create_client(ChangeState, 'standing/change_state')
        timeout = self.tuning['test']['ready_timeout']
        if not client.wait_for_service(timeout_sec=timeout):
            raise TimeoutError('生命周期服务未就绪')
        request = ChangeState.Request(transition=Transition(id=transition))
        future = client.call_async(request)
        self.wait(future.done, timeout)
        success = future.result().success
        self.destroy_client(client)
        self.events.append(dict(time=self.latest['time'], lifecycle=transition, success=success))
        return success

    def apply(self, force: list[float], torque: list[float], seconds: float,
              phase: str, until: Callable[[], bool] | None = None) -> list[dict[str, Any]]:
        message = EntityWrench(entity=self.entity)
        for axis, f, t in zip(('x', 'y', 'z'), force, torque):
            setattr(message.wrench.force, axis, f)
            setattr(message.wrench.torque, axis, t)
        self.events.append(dict(time=self.latest['time'], event=phase, force=force, torque=torque))
        self.wrench.publish(message)
        try:
            return self.collect(seconds, phase, until)
        finally:
            # 持续外力无论成功或失败均清除；保护试验结束后不遗留施力。
            self.clear.publish(self.entity)
            self.events.append(dict(time=self.latest['time'], event=phase+'_end'))
            rclpy.spin_once(self, timeout_sec=.01)

    def metrics(self, rows: list[dict[str, Any]]) -> dict[str, Any]:
        if len(rows) < 2:
            raise ValueError('验收有效采样不足')
        positions = np.array([r['position'] for r in rows])
        contacts = np.array([r['contacts'] for r in rows])
        times = np.array([r['time'] for r in rows])
        return dict(seconds=float(times[-1]-times[0]), samples=len(rows),
            maximum_height_error=float(np.max(np.abs(positions[:, 2]-self.tuning['height']))),
            maximum_tilt=max(r['tilt'] for r in rows),
            drift=float(np.max(np.linalg.norm(positions[:, :2]-positions[0, :2], axis=1))),
            four_contact_fraction=float(np.mean(np.sum(contacts, axis=1) == 4)),
            maximum_sample_gap=float(np.max(np.diff(times))),
            maximum_feedback_age=max(r['age'] for r in rows),
            maximum_native_age=max(r['time']-r['native_time'] for r in rows),
            native_modes=sorted({r['native_mode'] for r in rows}),
            modes=sorted({r['mode'] for r in rows}))

    def stable(self, metrics: dict[str, Any]) -> bool:
        c = self.tuning['test']
        return (metrics['maximum_height_error'] < c['maximum_height_error']
                and metrics['maximum_tilt'] < c['maximum_tilt']
                and metrics['drift'] < c['maximum_drift']
                and metrics['four_contact_fraction'] >= c['minimum_contact_fraction']
                and metrics['maximum_sample_gap'] < c['maximum_sample_gap']
                and metrics['maximum_feedback_age'] < self.tuning['sensor_timeout']
                and metrics['maximum_native_age'] < self.tuning['sensor_timeout']
                and metrics['native_modes'] == [1.0]
                and metrics['modes'] == ['standing'])

    def watchdog(self) -> dict[str, Any]:
        self.phase = 'watchdog'
        inactive = self.lifecycle(Transition.TRANSITION_DEACTIVATE)
        rows = self.collect(self.tuning['test']['watchdog_seconds'], 'watchdog')
        observed = any(r['native_mode'] == -1.0 for r in rows)
        active = self.lifecycle(Transition.TRANSITION_ACTIVATE)
        self.wait(lambda: self.latest.get('mode') == 'standing', self.tuning['test']['rise_timeout'])
        recovered = self.metrics(self.collect(self.tuning['test']['reset_stand_seconds'], 'watchdog_recovery'))
        return dict(passed=inactive and observed and active and self.stable(recovered),
                    observed=observed, recovered=recovered)

    def run(self) -> dict[str, Any]:
        c = self.tuning['test']
        self.wait(lambda: bool(self.latest) and self.wrench.get_subscription_count() > 0
                  and self.clear.get_subscription_count() > 0, c['ready_timeout'])
        self.require_free_effort_model()
        self.wait(lambda: self.latest.get('mode') == 'standing', c['rise_timeout'])
        self.collect(c['recovery_seconds'], 'settle')
        steady = self.metrics(self.collect(c['stand_seconds'], 'steady'))
        self.get_logger().info(f'30 秒站立记录：{steady}')
        push = self.metrics(self.apply(c['push_force'], c['push_torque'], c['push_seconds'], 'push'))
        recovery_rows = self.collect(c['recovery_seconds'], 'recovery')
        recovery = self.metrics(recovery_rows[-int(self.tuning['telemetry_rate']):])
        self.phase = 'requested_protection'
        requested = self.service('stand/protect')
        # 服务响应与遥测来自不同话题，等待已观察到锁存状态再统计。
        self.wait(lambda: self.latest.get('mode') == 'protected', c['rise_timeout'])
        protected = self.collect(c['reset_hold_seconds'], 'requested_protection')
        self.phase = 'reset_rising'
        reset = self.service('stand/reset')
        if not reset:
            raise ValueError('扶正蹲伏后仍未通过安全复位检查')
        self.wait(lambda: self.latest.get('mode') == 'standing', c['rise_timeout'])
        reset_stand = self.metrics(self.collect(c['reset_stand_seconds'], 'reset_stand'))
        watchdog = self.watchdog()
        fall_rows = self.apply([0., 0., 0.], c['fall_torque'], c['fall_seconds'], 'fall',
            lambda: self.latest['mode'] == 'protected' and self.latest['tilt'] > self.tuning['fall_tilt'])
        self.wait(lambda: self.latest.get('mode') == 'protected', c['rise_timeout'])
        fall_reason = self.latest['reason']
        # 首个触发可为超速；几何倾倒与保护锁存分别核验，不能强制覆盖首因。
        fall_tilt = max(r['tilt'] for r in fall_rows)
        fall_reset = self.service('stand/reset')
        limits = StandingCore(official_robot(), list(self.cfg['joints']), self.tuning).effort_limits
        maximum = np.max(np.abs(np.array([r['effort'] for r in self.rows])), axis=0)
        checks = dict(free_effort_model=True, steady=self.stable(steady), recovered=self.stable(recovery),
            physical_push=push['maximum_tilt'] > steady['maximum_tilt']+c['minimum_push_tilt_change'],
            output_limits=bool(np.all(maximum <= limits+1e-8)),
            protection_latched=requested and all(r['mode'] == 'protected' for r in protected),
            safe_reset=reset and self.stable(reset_stand), watchdog=watchdog['passed'],
            fall_detected=fall_tilt > self.tuning['fall_tilt'] and self.latest['mode'] == 'protected',
            fallen_reset_rejected=not fall_reset)
        return dict(passed=all(checks.values()), checks=checks, steady=steady, push=push,
            recovery=recovery, reset_stand=reset_stand, watchdog=watchdog,
            fall_reason=fall_reason, fall_tilt=fall_tilt,
            maximum_effort=maximum.tolist(), effort_limits=limits.tolist(),
            configuration=self.tuning, events=self.events)

    def save_csv(self, output: Path) -> None:
        # JSON 数组保留全部 12 关节，CSV 每行对应一次仿真时间遥测。
        if not self.rows:
            return
        fields = list(self.rows[0])
        with (output/'telemetry.csv').open('w') as stream:
            writer = csv.DictWriter(stream, fieldnames=fields)
            writer.writeheader()
            writer.writerows({k: json.dumps(v) if isinstance(v, list) else v for k, v in row.items()} for row in self.rows)


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args(remove_ros_args()[1:])
    args.output.mkdir(parents=True, exist_ok=True)
    rclpy.init()
    node = StandingCheck()
    result: dict[str, Any] = {'passed': False}
    try:
        result = node.run()
    except (ValueError, RuntimeError, TimeoutError) as exc:
        node.get_logger().error(str(exc))
        result.update(error=str(exc), events=node.events)
    finally:
        node.clear.publish(node.entity)
        rclpy.spin_once(node, timeout_sec=.01)
        node.save_csv(args.output)
        (args.output/'results.json').write_text(json.dumps(result, indent=2, allow_nan=False)+'\n')
        node.destroy_node()
        rclpy.shutdown()
    if not result['passed']:
        raise SystemExit(1)
