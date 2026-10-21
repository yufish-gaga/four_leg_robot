"""阶段 4：无世界固定关节的 effort 驱动与生命周期站立控制。"""
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

from go1_gazebo.model import configuration


def generate_launch_description() -> LaunchDescription:
    # 控制节点提前订阅传感器；仅在转发控制器和完整反馈就绪后自动激活。
    share = Path(get_package_share_directory('go1_gazebo'))
    return LaunchDescription([
        DeclareLaunchArgument('gui', default_value='true'),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(str(share/'launch/go1.launch.py')),
            launch_arguments={'fixture': 'false', 'effort': 'true', 'gui': LaunchConfiguration('gui')}.items()),
        Node(package='go1_gazebo', executable='standing', namespace=configuration()['namespace'],
             parameters=[{'use_sim_time': True}], output='screen'),
    ])
