"""真实进程信号不能打断正在执行的消息回调；运行期错误仍必须传播。"""
import os
import signal

import pytest

from go1_gazebo.stop_signals import StopSignals


@pytest.mark.parametrize('signum', [signal.SIGINT, signal.SIGTERM])
def test_signal_marks_stop_and_allows_current_callback_to_finish(signum: int) -> None:
    previous = signal.getsignal(signum)
    events = []
    with StopSignals() as stopping:
        # 对应原来 take_message 转换被异步异常打断的路径，信号之后代码须正常完成。
        events.append('take_started')
        os.kill(os.getpid(), signum)
        events.append('take_finished')
        assert stopping.requested
    assert events == ['take_started', 'take_finished']
    assert signal.getsignal(signum) == previous


def test_runtime_error_is_never_hidden_and_handlers_are_restored() -> None:
    previous = signal.getsignal(signal.SIGINT)
    with pytest.raises(RuntimeError, match='real_running_error'):
        with StopSignals():
            raise RuntimeError('real_running_error')
    assert signal.getsignal(signal.SIGINT) == previous
