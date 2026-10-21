"""窗口所有权与服务响应边界，防止录入其他应用或把失败请求当成成功。"""
import subprocess
from types import SimpleNamespace
from typing import Any

import pytest

import record_gazebo


def test_only_selects_window_owned_by_this_launch(monkeypatch: pytest.MonkeyPatch) -> None:
    # 同名 Gazebo 窗口属于其他进程时也必须跳过。
    tree = ('0x1 "Gazebo": ("ign-gazebo-gui" "Gazebo GUI") 1000x845+0+0\n'
            '0x2 "Gazebo": ("ign-gazebo-gui" "Gazebo GUI") 1600x1000+10+45\n')
    def output(command: list[str], **kwargs: Any) -> str:
        if command[0] == 'xwininfo':
            return tree
        return '_NET_WM_PID(CARDINAL) = '+('999' if command[2] == '0x1' else '123')
    monkeypatch.setattr(record_gazebo.subprocess, 'check_output', output)
    monkeypatch.setattr(record_gazebo, 'children', lambda process, tracked: None)
    assert record_gazebo.window({}, SimpleNamespace(pid=123), {123: 1.}) == ('0x2', 1600, 1000)
    assert record_gazebo.window({}, SimpleNamespace(pid=321), {321: 1.}) is None


def test_rejects_negative_service_acknowledgement(monkeypatch: pytest.MonkeyPatch) -> None:
    # 退出码 0 不能代替 Gazebo 对控制请求的实际成功响应。
    monkeypatch.setattr(record_gazebo.subprocess, 'run', lambda *args, **kwargs:
        subprocess.CompletedProcess(args[0], 0, stdout='data: false\n', stderr=''))
    with pytest.raises(RuntimeError, match='Gazebo 服务失败'):
        record_gazebo.service({}, dict(service_timeout_ms=10, startup_timeout=1.),
                              '/world/flat/control', 'WorldControl', 'pause: false')
