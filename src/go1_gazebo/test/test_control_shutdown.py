"""停机顺序必须先输出保护、停止执行器，再销毁节点和 context。"""
from types import SimpleNamespace
from unittest.mock import Mock, patch

from rclpy.signals import SignalHandlerOptions

from go1_gazebo.standing_node import run_control_node


def test_signal_shutdown_is_serial_and_bounded() -> None:
    order = []
    command = Mock(publish=lambda msg: order.append(('command', msg.data)))
    node = SimpleNamespace(command=command, trigger_configure=Mock(),
        tuning={'sensor_timeout': .15}, destroy_node=lambda: order.append(('node', None)))
    executor = Mock()
    executor.spin_once.side_effect = KeyboardInterrupt
    executor.shutdown.side_effect = lambda: order.append(('executor', None))
    with patch('go1_gazebo.standing_node.rclpy.init') as init, \
            patch('go1_gazebo.standing_node.rclpy.ok', return_value=True), \
            patch('go1_gazebo.standing_node.rclpy.shutdown', side_effect=lambda: order.append(('context', None))), \
            patch('go1_gazebo.standing_node.SingleThreadedExecutor', return_value=executor), \
            patch('go1_gazebo.standing_node.signal.signal'):
        run_control_node(lambda: node)
    init.assert_called_once_with(signal_handler_options=SignalHandlerOptions.NO)
    executor.spin_once.assert_called_once_with(timeout_sec=.15)
    assert [event[0] for event in order] == ['command', 'executor', 'node', 'context']
    assert list(order[0][1]) == [0.]*25
