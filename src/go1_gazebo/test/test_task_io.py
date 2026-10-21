"""任务节点的通信边界与仿真停时检测；不需要启动 DDS。"""
from pathlib import Path
from types import SimpleNamespace

import pytest
from nav_msgs.msg import Odometry

from go1_gazebo.task_node import TaskMonitor, save_result
from go1_gazebo.task_rules import TaskJudge
from go1_gazebo.terrain_config import layout, load_config


def monitor() -> SimpleNamespace:
    cfg = load_config(Path(__file__).parents[1]/'config/terrain.yaml')
    task = TaskJudge(layout(cfg, 'flat'))
    return SimpleNamespace(judge=task, last_sim=2., wall_start=0., wall_progress=1.,
        odom=None, telemetry={}, rows=[], get_clock=lambda: SimpleNamespace(
            now=lambda: SimpleNamespace(nanoseconds=2_000_000_000)))


def test_missing_feedback_after_start_is_failure(monkeypatch: pytest.MonkeyPatch) -> None:
    node = monitor()
    node.judge.state, node.judge.start_time = 'running', 1.
    monkeypatch.setattr('go1_gazebo.task_node.time.monotonic', lambda: 2.)
    TaskMonitor.evaluate(node)
    assert node.judge.reason == 'missing_feedback'


def test_sim_clock_stall_and_start_not_ready(monkeypatch: pytest.MonkeyPatch) -> None:
    node = monitor()
    monkeypatch.setattr('go1_gazebo.task_node.time.monotonic', lambda: 100.)
    TaskMonitor.evaluate(node)
    assert node.judge.reason == 'start_not_ready'
    node = monitor()
    node.judge.state, node.judge.start_time = 'running', 1.
    TaskMonitor.evaluate(node)
    assert node.judge.reason == 'clock_stalled'


def test_invalid_json_logs_and_latches() -> None:
    node = monitor()
    errors = []
    node.get_logger = lambda: SimpleNamespace(error=errors.append)
    TaskMonitor.on_telemetry(node, SimpleNamespace(data='{broken'))
    assert node.judge.reason == 'invalid_telemetry' and errors


def test_failure_results_are_saved_without_samples(tmp_path: Path) -> None:
    # 启动失败也必须留下 JSON，不能只有成功路径才有成绩。
    node = monitor()
    node.judge.fail('start_not_ready')
    save_result(tmp_path, node.judge.result(), [])
    assert 'start_not_ready' in (tmp_path/'results.json').read_text()


def test_zero_quaternion_is_rejected(monkeypatch: pytest.MonkeyPatch) -> None:
    node = monitor()
    node.odom = Odometry()
    node.odom.pose.pose.orientation.w = 0.
    node.telemetry = dict(time=2., mode='standing')
    monkeypatch.setattr('go1_gazebo.task_node.time.monotonic', lambda: 2.)
    with pytest.raises(ValueError, match='四元数'):
        TaskMonitor.evaluate(node)
