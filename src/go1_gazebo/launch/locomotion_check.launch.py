"""阶段 5 爬行、对角步态与完整启停验收，退出前先停止本次 Gazebo 服务器。"""
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, EmitEvent, ExecuteProcess,
                            IncludeLaunchDescription, RegisterEventHandler)
from launch.event_handlers import OnProcessExit
from launch.conditions import IfCondition
from launch.events import Shutdown
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

from go1_gazebo.model import configuration

from go1_gazebo.simulation_launch import stop_command


def generate_launch_description() -> LaunchDescription:
    # 单独进程记录数据，失败结果也写盘；复用已验证的原生停止服务。
    share = Path(get_package_share_directory('go1_gazebo'))
    checker = Node(package='go1_gazebo', executable='check_locomotion',
        namespace=configuration()['namespace'], arguments=['--output', LaunchConfiguration('output_dir')],
        parameters=[{'use_sim_time': True}], output='screen')
    stop = ExecuteProcess(cmd=stop_command(), output='screen')
    return LaunchDescription([
        DeclareLaunchArgument('gui', default_value='false'),
        # 实际窗口录制等待编码完成后收尾；普通回归默认仍自动停止。
        DeclareLaunchArgument('auto_shutdown', default_value='true'),
        DeclareLaunchArgument('output_dir', default_value='stage5_results'),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(str(share/'launch/locomotion.launch.py')),
            launch_arguments={'gui': LaunchConfiguration('gui')}.items()),
        RegisterEventHandler(OnProcessExit(target_action=checker, on_exit=[stop]),
                             condition=IfCondition(LaunchConfiguration('auto_shutdown'))),
        RegisterEventHandler(OnProcessExit(target_action=stop,
            on_exit=[EmitEvent(event=Shutdown(reason='平地启停验收结束'))])),
        checker,
    ])
