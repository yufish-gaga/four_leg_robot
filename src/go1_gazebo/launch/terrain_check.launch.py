"""阶段六地形验收：真实碰撞探针与 Go1 起点站立，不要求爬坡或上阶。"""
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
    # 失败也保存 JSON，检查器退出后先停止 Gazebo 原生服务器。
    share = Path(get_package_share_directory('go1_gazebo'))
    output = LaunchConfiguration('output_dir')
    checker = Node(package='go1_gazebo', executable='check_terrain', arguments=['--bundle', output],
                   parameters=[{'use_sim_time': True}], output='screen')
    stop = ExecuteProcess(cmd=stop_command(), output='screen')
    return LaunchDescription([
        DeclareLaunchArgument('scene', default_value='flat'),
        DeclareLaunchArgument('config', default_value=''),
        DeclareLaunchArgument('output_dir', default_value='stage6_results'),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(str(share/'launch/terrain.launch.py')),
            launch_arguments={'scene': LaunchConfiguration('scene'), 'config': LaunchConfiguration('config'),
                'output_dir': output, 'probes': 'true', 'monitor': 'false'}.items()),
        RegisterEventHandler(OnProcessExit(target_action=checker, on_exit=[stop])),
        RegisterEventHandler(OnProcessExit(target_action=stop,
            on_exit=[EmitEvent(event=Shutdown(reason='地形碰撞与出生点验收结束'))])), checker,
    ])
