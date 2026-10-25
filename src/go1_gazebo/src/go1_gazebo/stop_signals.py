"""关闭信号只设置标记，避免在 rclpy 底层消息转换过程中抛出异步异常。"""
import signal
from types import FrameType, TracebackType


class StopSignals:
    def __init__(self) -> None:
        self.requested = False
        self.previous: dict[signal.Signals, signal.Handlers] = {}

    def handle(self, signum: int, frame: FrameType | None) -> None:
        # 主循环在当前回调结束后读取标记，再按顺序关闭执行器和 context。
        self.requested = True

    def __enter__(self) -> 'StopSignals':
        self.previous = {s: signal.signal(s, self.handle) for s in (signal.SIGINT, signal.SIGTERM)}
        return self

    def __exit__(self, kind: type[BaseException] | None, error: BaseException | None,
                 trace: TracebackType | None) -> None:
        # 恢复外层处理器；上下文管理器不吞掉任何运行期异常。
        for signum, handler in self.previous.items():
            signal.signal(signum, handler)
