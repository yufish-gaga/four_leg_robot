"""Humble / Fortress 6.18：模型、控制器和桥接的最小启动入口。"""
from pathlib import Path
from typing import Any

from ament_index_python.packages import get_package_share_directory
from launch import LaunchContext, LaunchDescription
from launch.action import Action
from launch.actions import (AppendEnvironmentVariable, DeclareLaunchArgument,
                            IncludeLaunchDescription, OpaqueFunction, RegisterEventHandler)
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

from go1_gazebo.model import configuration, robot_description


def setup(context: LaunchContext) -> list[Action]:
    # 只在启动时生成模型，重型仿真由 Gazebo 进程承担。
    cfg = configuration()
    if cfg.get('simulator') == 'classic':
        # 主入口切换到传统 Gazebo 11，Fortress 历史冻结版本保持可追溯。
        from go1_gazebo.classic_launch import setup_classic
        return setup_classic(context, cfg)
    return setup_fortress(context, cfg)


def setup_fortress(context: LaunchContext, cfg: dict[str, Any]) -> list[Action]:
    # 保留历史 Fortress 入口，当前默认配置使用 Classic。
    share = Path(get_package_share_directory('go1_gazebo'))
    desc = Path(get_package_share_directory('go1_description'))
    fixture = LaunchConfiguration('fixture').perform(context).lower() == 'true'
    gui = LaunchConfiguration('gui').perform(context).lower() == 'true'
    # 独立力矩入口保留阶段 2、3 的位置控制配置及默认行为。
    effort = LaunchConfiguration('effort').perform(context).lower() == 'true'
    cfg['command_interface'] = 'effort' if effort else 'position'
    control_file = 'effort_controllers.yaml' if effort else 'controllers.yaml'
    # 行走采用独立电机响应参数，保留阶段 4 已验收的保守力矩变化率。
    if LaunchConfiguration('walking').perform(context).lower() == 'true':
        if not effort or fixture:
            raise ValueError('行走仅允许自由机身 effort 模式')
        control_file = 'walking_controllers.yaml'
    height = cfg['fixture_height'] if fixture else cfg['spawn_height']
    # 参数化地形仅替换场景、出生点和接触摩擦，旧入口默认值保持原样。
    world_file = LaunchConfiguration('world_file').perform(context) or str(share/'urdf/flat.sdf')
    cfg['foot_friction'] = float(LaunchConfiguration('foot_friction').perform(context) or cfg['foot_friction'])
    height = LaunchConfiguration('spawn_z').perform(context) or str(height)
    # 台阶入口按需启用非足端碰撞监测。
    cfg['collision_monitor'] = LaunchConfiguration('collision_monitor').perform(context) == 'true'
    robot = robot_description(cfg, share / 'config' / control_file, fixture)
    rsp = Node(package='robot_state_publisher', executable='robot_state_publisher',
               namespace=cfg['namespace'], parameters=[{'robot_description': robot,
                                                       'use_sim_time': True}])
    spawn = Node(package='ros_gz_sim', executable='create', arguments=[
        '-world', cfg['world'], '-topic', f'/{cfg["namespace"]}/robot_description',
        '-name', cfg['model_name'], '-z', str(height),
        '-x', LaunchConfiguration('spawn_x'), '-y', LaunchConfiguration('spawn_y')], output='screen')
    common = controller_arguments(context, cfg)
    state = Node(package='controller_manager', executable='spawner',
                 arguments=['joint_state_broadcaster'] + common, output='screen')
    control = Node(package='controller_manager', executable='spawner',
                   arguments=['joint_effort_controller' if effort else 'joint_trajectory_controller'] + common, output='screen')
    gz = Path(get_package_share_directory('ros_gz_sim')) / 'launch/gz_sim.launch.py'
    args = gazebo_arguments(context, share, world_file, gui)
    monitors = collision_bridges(cfg)
    return monitors+[
        AppendEnvironmentVariable('IGN_GAZEBO_RESOURCE_PATH', str(desc.parent)),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(str(gz)),
                                 launch_arguments={'gz_args': args}.items()),
        rsp, Node(package='ros_gz_bridge', executable='parameter_bridge',
                  parameters=[{'config_file': str(share / 'config/bridge.yaml'),
                               'use_sim_time': True}], output='screen'),
        RegisterEventHandler(OnProcessExit(target_action=spawn, on_exit=[state])),
        RegisterEventHandler(OnProcessExit(target_action=state, on_exit=[control])),
        spawn,
    ]


def gazebo_arguments(context: LaunchContext, share: Path, world_file: str, gui: bool) -> str:
    # 图形入口直接显示官方 Go1 近景，窗口录屏与物理控制独立。
    paused = LaunchConfiguration('paused').perform(context).lower() == 'true'
    args = f'{"" if gui else "-s "}{"" if paused else "-r "}-v 2 "{world_file}"'
    if gui:
        args += f' --gui-config "{share / "config/gazebo_gui.config"}"'
    return args


def controller_arguments(context: LaunchContext, cfg: dict[str, Any]) -> list[str]:
    # 暂停启动时控制器切换要等第一次物理更新，留出图形与录像准备时间。
    args = ['--controller-manager', f'/{cfg["namespace"]}/controller_manager']
    if LaunchConfiguration('paused').perform(context).lower() == 'true':
        args += ['--switch-timeout', str(cfg['paused_controller_timeout'])]
    return args


def collision_bridges(cfg: dict[str, Any]) -> list[Action]:
    # 仅台阶场景开启额外接触桥接，避免改变现有基线的传感器负载。
    monitors = []
    if cfg['collision_monitor']:
        links = ['trunk']+[f'{leg}_{part}' for leg in cfg['legs'] for part in ('thigh', 'calf')]
        monitors = [Node(package='ros_gz_bridge', executable='parameter_bridge',
            arguments=[f'/{cfg["namespace"]}/collisions/{link}@ros_gz_interfaces/msg/Contacts[ignition.msgs.Contacts' for link in links],
            parameters=[{'use_sim_time': True}], output='screen')]
    return monitors


def generate_launch_description() -> LaunchDescription:
    return LaunchDescription([
        DeclareLaunchArgument('collision_monitor', default_value='false'),
        DeclareLaunchArgument('gui', default_value='true'),
        DeclareLaunchArgument('paused', default_value='false'),
        DeclareLaunchArgument('fixture', default_value='false'),
        DeclareLaunchArgument('effort', default_value='false'),
        DeclareLaunchArgument('walking', default_value='false'),
        DeclareLaunchArgument('world_file', default_value=''),
        DeclareLaunchArgument('spawn_x', default_value='0'),
        DeclareLaunchArgument('spawn_y', default_value='0'),
        DeclareLaunchArgument('spawn_z', default_value=''),
        DeclareLaunchArgument('foot_friction', default_value=''),
        OpaqueFunction(function=setup),
    ])
