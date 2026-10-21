"""生成冻结的参数化场景，选择站立/行走控制，按需开启统一任务记录。"""
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchContext, LaunchDescription
from launch.action import Action
from launch.actions import (DeclareLaunchArgument, EmitEvent, ExecuteProcess,
                            IncludeLaunchDescription, OpaqueFunction, RegisterEventHandler)
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

from go1_gazebo.model import configuration
from go1_gazebo.terrain import save_bundle
from go1_gazebo.terrain_config import load_config

from go1_gazebo.simulation_launch import stop_command


def setup(context: LaunchContext) -> list[Action]:
    # 先保存实际使用的配置和 SDF，再启动物理进程，记录器读取同一份 manifest。
    value = lambda key: LaunchConfiguration(key).perform(context)
    share = Path(get_package_share_directory('go1_gazebo'))
    cfg = load_config(Path(value('config')) if value('config') else None)
    output = Path(value('output_dir')).resolve()
    save_bundle(cfg, value('scene'), output, value('probes') == 'true')
    control = value('control')
    if control not in ('standing', 'walking', 'slope', 'stairs', 'combined'):
        raise ValueError('control 只能为 standing、walking、slope、stairs 或 combined')
    x, y, z = cfg['robot']['spawn']
    actions = [IncludeLaunchDescription(PythonLaunchDescriptionSource(str(share/'launch/go1.launch.py')),
        launch_arguments={'gui': value('gui'), 'paused': value('paused'), 'effort': 'true',
            'walking': str(control != 'standing').lower(), 'world_file': str(output/'world.sdf'),
            'spawn_x': str(x), 'spawn_y': str(y), 'spawn_z': str(z),
            'foot_friction': str(cfg['geometry']['friction']),
            'collision_monitor': str(control in ('stairs', 'combined')).lower()}.items()),
        # 斜坡控制器读取与任务判定相同的冻结 manifest。
        Node(package='go1_gazebo', executable={'walking': 'locomotion', 'slope': 'slope_locomotion', 'stairs': 'stairs_locomotion', 'combined': 'combined_locomotion', 'standing': 'standing'}[control],
            arguments=['--bundle', str(output)] if control in ('slope', 'stairs', 'combined') else [],
            parameters=[{'use_sim_time': True}], output='screen')]
    if value('probes') == 'true':
        actions.append(Node(package='ros_gz_bridge', executable='parameter_bridge',
            arguments=['/model/terrain_probes/pose@tf2_msgs/msg/TFMessage[ignition.msgs.Pose_V'],
            remappings=[('/model/terrain_probes/pose', '/'+configuration()['namespace']+'/terrain/probes')],
            parameters=[{'use_sim_time': True}], output='screen'))
    if value('monitor') == 'true':
        monitor = Node(package='go1_gazebo', executable='terrain_task',
            arguments=['--bundle', str(output)], parameters=[{'use_sim_time': True}], output='screen')
        # 任务有了终态就结束本次场景，避免失败后速度发布器仍驱动机器人。
        stop = ExecuteProcess(cmd=stop_command(), output='screen')
        actions += [RegisterEventHandler(OnProcessExit(target_action=monitor, on_exit=[stop])),
            RegisterEventHandler(OnProcessExit(target_action=stop,
                on_exit=[EmitEvent(event=Shutdown(reason='统一地形任务结束'))])), monitor]
    return actions


def generate_launch_description() -> LaunchDescription:
    return LaunchDescription([
        DeclareLaunchArgument('scene', default_value='flat'),
        DeclareLaunchArgument('config', default_value=''),
        DeclareLaunchArgument('output_dir', default_value='stage6_results'),
        DeclareLaunchArgument('control', default_value='standing'),
        DeclareLaunchArgument('gui', default_value='true'),
        DeclareLaunchArgument('paused', default_value='false'),
        DeclareLaunchArgument('probes', default_value='false'),
        DeclareLaunchArgument('monitor', default_value='true'),
        OpaqueFunction(function=setup),
    ])
