"""一条命令复现阶段 3：固定机身、四腿逐个验收、完成后关闭仿真。"""
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, EmitEvent, ExecuteProcess,
                            IncludeLaunchDescription, RegisterEventHandler)
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

from go1_gazebo.model import configuration

from go1_gazebo.simulation_launch import stop_command


def generate_launch_description() -> LaunchDescription:
    # 验收工具自己等待模型、控制器和动作接口；不向 launch 中塞运动学逻辑。
    share = Path(get_package_share_directory('go1_gazebo'))
    checker = Node(package='go1_gazebo', executable='check_foot_trajectory',
                   name='foot_trajectory_check', namespace=configuration()['namespace'],
                   arguments=['--output', LaunchConfiguration('output_dir')],
                   parameters=[{'use_sim_time': True}], output='screen')
    # ros_gz 的 shell 包装进程不能可靠转发 SIGINT，先通过原生服务停止服务器。
    stop = ExecuteProcess(cmd=stop_command(), output='screen')
    return LaunchDescription([
        DeclareLaunchArgument('gui', default_value='false'),
        DeclareLaunchArgument('output_dir', default_value='stage3_results'),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(str(share/'launch/go1.launch.py')),
                                 launch_arguments={'fixture': 'true', 'gui': LaunchConfiguration('gui')}.items()),
        RegisterEventHandler(OnProcessExit(target_action=checker,
                                            on_exit=[stop])),
        RegisterEventHandler(OnProcessExit(target_action=stop,
            on_exit=[EmitEvent(event=Shutdown(reason='单腿轨迹验收进程已结束'))])),
        checker,
    ])
