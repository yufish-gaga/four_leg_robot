"""阶段 5 自由机身平地行走，仅启动一个关节目标生成器。"""
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

from go1_gazebo.model import configuration


def generate_launch_description() -> LaunchDescription:
    # 继续使用扭矩受限驱动，禁止借用悬挂或理想位置伺服完成行走。
    share = Path(get_package_share_directory('go1_gazebo'))
    return LaunchDescription([
        DeclareLaunchArgument('gui', default_value='true'),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(str(share/'launch/go1.launch.py')),
            launch_arguments={'fixture': 'false', 'effort': 'true', 'walking': 'true',
                              'gui': LaunchConfiguration('gui')}.items()),
        Node(package='go1_gazebo', executable='locomotion', namespace=configuration()['namespace'],
             parameters=[{'use_sim_time': True}], output='screen'),
    ])
