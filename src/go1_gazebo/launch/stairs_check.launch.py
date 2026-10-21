"""阶段八独立验收，结束后先停止 Gazebo 再关闭 ROS 进程。"""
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

from go1_gazebo.simulation_launch import stop_command


def generate_launch_description() -> LaunchDescription:
    share = Path(get_package_share_directory('go1_gazebo'))
    output = LaunchConfiguration('output_dir')
    checker = Node(package='go1_gazebo', executable='check_stairs', arguments=['--bundle', output],
        parameters=[{'use_sim_time': True}], output='screen')
    # 复用已验证的原生停止顺序，失败也保留 CSV 与 JSON。
    stop = ExecuteProcess(cmd=stop_command(), output='screen')
    return LaunchDescription([
        DeclareLaunchArgument('output_dir', default_value='stage8_results'),
        DeclareLaunchArgument('config', default_value=''),
        DeclareLaunchArgument('scene', default_value='stairs'),
        DeclareLaunchArgument('gui', default_value='false'),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(str(share/'launch/terrain.launch.py')),
            launch_arguments={'scene': LaunchConfiguration('scene'), 'config': LaunchConfiguration('config'),
                'output_dir': output, 'gui': LaunchConfiguration('gui'), 'control': 'stairs', 'monitor': 'false'}.items()),
        RegisterEventHandler(OnProcessExit(target_action=checker, on_exit=[stop])),
        RegisterEventHandler(OnProcessExit(target_action=stop,
            on_exit=[EmitEvent(event=Shutdown(reason='台阶爬行验收结束'))])), checker,
    ])
