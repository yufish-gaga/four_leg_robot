"""同刻定时回调只跳过，真正的倒退仍必须进入控制核心的保护路径。"""
from types import SimpleNamespace
from unittest.mock import Mock

import pytest

from go1_gazebo.standing_node import StandingNode


def test_duplicate_timer_callback_does_not_call_core_or_publish() -> None:
    core = Mock(mode='standing', last_time=1.)
    node = SimpleNamespace(core=core, duplicate_control_ticks=0,
        feedback=lambda: (Mock(), .01), get_clock=lambda: SimpleNamespace(
            now=lambda: SimpleNamespace(nanoseconds=1_000_000_000)))
    StandingNode.tick(node)
    assert node.duplicate_control_ticks == 1
    core.step.assert_not_called()


def test_clock_rewind_is_not_filtered_as_duplicate() -> None:
    state = Mock()
    core = Mock(mode='protected', last_time=2.)
    core.step.return_value = [0.]*12
    node = SimpleNamespace(core=core, duplicate_control_ticks=0, enabled=False,
        auto_activate=False, feedback=lambda: (state, .01), get_clock=lambda: SimpleNamespace(
            now=lambda: SimpleNamespace(nanoseconds=1_000_000_000)),
        control_message=Mock(return_value=[]), native=[], publish_telemetry=Mock(), last_mode='protected')
    StandingNode.tick(node)
    core.step.assert_called_once_with(state, 1., .01)
    assert node.duplicate_control_ticks == 0


@pytest.mark.parametrize('age,last_time,skip', [(-.001, .99, True), (-.006, .99, False), (-.001, 2., False)])
def test_future_feedback_waits_only_one_control_period(age: float, last_time: float, skip: bool) -> None:
    # 只等待正常跨话题乱序，较大未来时间戳与真正时钟回退必须继续走核心保护。
    state = Mock()
    core = Mock(mode='protected', last_time=last_time)
    core.step.return_value = [0.]*12
    node = SimpleNamespace(core=core, duplicate_control_ticks=0, enabled=False,
        tuning={'control_rate': 200.}, auto_activate=False, feedback=lambda: (state, age),
        get_clock=lambda: SimpleNamespace(now=lambda: SimpleNamespace(nanoseconds=1_000_000_000)),
        control_message=Mock(return_value=[]), native=[], publish_telemetry=Mock(), last_mode='protected')
    StandingNode.tick(node)
    if skip:
        core.step.assert_not_called()
        node.publish_telemetry.assert_not_called()
    else:
        core.step.assert_called_once_with(state, 1., age)
