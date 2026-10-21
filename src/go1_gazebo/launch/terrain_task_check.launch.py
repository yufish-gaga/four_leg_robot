"""平地短程验证统一任务记录入口，终点停稳条件与正式配置相同。"""
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
import yaml
from launch import LaunchContext, LaunchDescription
from launch.action import Action
from launch.actions import (DeclareLaunchArgument, EmitEvent, ExecuteProcess,
                            IncludeLaunchDescription, OpaqueFunction, RegisterEventHandler)
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

from go1_gazebo.terrain_config import load_config

from go1_gazebo.simulation_launch import stop_command


def setup(context: LaunchContext) -> list[Action]:
    # 缩短测试路线只影响此入口，冻结后的完整输入也保存到输出目录。
    output = Path(LaunchConfiguration('output_dir').perform(context)).resolve()
    custom = LaunchConfiguration('config').perform(context)
    cfg = load_config(Path(custom) if custom else None)
    cfg['geometry'].update(flat_finish=cfg['smoke']['finish'], flat_end=cfg['smoke']['end'])
    output.mkdir(parents=True, exist_ok=True)
    if (output/'results.json').exists():
        raise ValueError('请使用新测试目录')
    input_file = output/'input.yaml'
    input_file.write_text(yaml.safe_dump(cfg, sort_keys=False))
    share = Path(get_package_share_directory('go1_gazebo'))
    monitor = Node(package='go1_gazebo', executable='terrain_task',
        arguments=['--bundle', str(output)], parameters=[{'use_sim_time': True}], output='screen')
    stop = ExecuteProcess(cmd=stop_command(), output='screen')
    actions = [IncludeLaunchDescription(PythonLaunchDescriptionSource(str(share/'launch/terrain.launch.py')),
        launch_arguments={'scene': 'flat', 'output_dir': str(output), 'config': str(input_file),
                          'control': 'walking', 'monitor': 'false'}.items()),
        RegisterEventHandler(OnProcessExit(target_action=monitor, on_exit=[stop])),
        RegisterEventHandler(OnProcessExit(target_action=stop,
            on_exit=[EmitEvent(event=Shutdown(reason='统一任务规则集成测试结束'))])), monitor]
    if LaunchConfiguration('drive').perform(context) == 'true':
        actions.append(Node(package='go1_gazebo', executable='terrain_task_drive',
            arguments=['--bundle', str(output)], parameters=[{'use_sim_time': True}], output='screen'))
    return actions


def generate_launch_description() -> LaunchDescription:
    return LaunchDescription([
        DeclareLaunchArgument('output_dir', default_value='stage6_results'),
        DeclareLaunchArgument('config', default_value=''),
        DeclareLaunchArgument('drive', default_value='true'),
        OpaqueFunction(function=setup),
    ])
