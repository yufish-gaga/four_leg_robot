"""Gazebo Classic 11 真实服务端、传统窗口、模型和控制器启动。"""
from pathlib import Path
import re
import subprocess
from typing import Any

from ament_index_python.packages import get_package_prefix, get_package_share_directory
from launch import LaunchContext
from launch.action import Action
from launch.actions import ExecuteProcess, RegisterEventHandler, SetEnvironmentVariable
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit
from launch.logging import launch_config
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

from go1_gazebo.model import robot_description


def primary_window(cfg: dict[str, Any]) -> dict[str, str]:
    # 映射窗口前写入本次启动专用 INI，避免先在副屏出现，也不改用户全局配置。
    monitors = subprocess.check_output(['xrandr', '--listmonitors'], text=True)
    primary = next((line for line in monitors.splitlines() if '*' in line), '')
    bounds = re.search(r'(\d+)/\d+x(\d+)/\d+([+-]\d+)([+-]\d+)', primary)
    if bounds is None:
        raise RuntimeError('无法确认 X11 主屏；请设置主屏后重试，后台仿真可使用 gui:=false')
    width, height, x, y = map(int, bounds.groups())
    settings = cfg['classic']['gui']
    margin = settings['margin']
    width = min(settings['width'], width-2*margin)
    height = min(settings['height'], height-2*margin)
    if min(width, height) <= 0:
        raise ValueError('主屏可用尺寸小于 Gazebo 窗口边距')
    path = Path(launch_config.log_dir)/'classic_gui.ini'
    path.write_text(f'[geometry]\nx={x+margin}\ny={y+margin}\nwidth={width}\nheight={height}\n')
    # 本机主屏硬件 GL 等待栅栏时会停画，软件渲染仅影响客户端显示。
    return {'GAZEBO_GUI_INI_FILE': str(path),
        'LIBGL_ALWAYS_SOFTWARE': str(int(settings['software_rendering']))}


def setup_classic(context: LaunchContext, cfg: dict[str, Any]) -> list[Action]:
    value = lambda name: LaunchConfiguration(name).perform(context)
    share = Path(get_package_share_directory('go1_gazebo'))
    fixture, effort, walking = (value(key).lower() == 'true' for key in ('fixture', 'effort', 'walking'))
    if walking and (not effort or fixture):
        raise ValueError('行走仅允许自由机身 effort 模式')
    cfg['command_interface'] = 'effort' if effort else 'position'
    cfg['foot_friction'] = float(value('foot_friction') or cfg['foot_friction'])
    cfg['collision_monitor'] = value('collision_monitor') == 'true'
    control = 'walking_controllers.yaml' if walking else 'effort_controllers.yaml' if effort else 'controllers.yaml'
    robot = robot_description(cfg, share/'config'/control, fixture)
    rsp = Node(package='robot_state_publisher', executable='robot_state_publisher', namespace=cfg['namespace'],
        parameters=[{'robot_description': robot, 'use_sim_time': True}])
    height = value('spawn_z') or str(cfg['fixture_height'] if fixture else cfg['spawn_height'])
    spawn = Node(package='gazebo_ros', executable='spawn_entity.py', arguments=[
        '-entity', cfg['model_name'], '-topic', f'/{cfg["namespace"]}/robot_description',
        '-x', value('spawn_x'), '-y', value('spawn_y'), '-z', height], output='screen')
    common = ['--controller-manager', f'/{cfg["namespace"]}/controller_manager']
    names = ['joint_state_broadcaster', 'joint_effort_controller' if effort else 'joint_trajectory_controller']
    # 暂停生成模型并成组加载控制器，避免空力矩期间自由落地打乱出生姿态。
    controllers = Node(package='controller_manager', executable='spawner',
        arguments=[*names, *common, '--inactive'], output='screen')
    client = ExecuteProcess(cmd=['gzclient', '--verbose'], output='screen',
        additional_env=primary_window(cfg) if value('gui').lower() == 'true' else {},
        condition=IfCondition(LaunchConfiguration('gui')))
    return [*simulator(context, share), rsp,
        Node(package='go1_gazebo', executable='classic_bridge', parameters=[{'use_sim_time': True,
            'collision_monitor': cfg['collision_monitor'], 'startup_controllers': names,
            'auto_start': value('paused') != 'true'}], output='screen'),
        # 模型生成成功后再启动客户端，避免世界尚未就绪时绑定到错误的主题空间。
        RegisterEventHandler(OnProcessExit(target_action=spawn, on_exit=[controllers, client])), spawn]


def simulator(context: LaunchContext, share: Path) -> list[Action]:
    # 从本机 Gazebo 安装元数据定位资源，避免依赖用户终端是否 source setup.sh。
    value = lambda name: LaunchConfiguration(name).perform(context)
    prefix = Path(subprocess.check_output(['pkg-config', '--variable=prefix', 'gazebo'], text=True).strip()).resolve()
    major = subprocess.check_output(['pkg-config', '--modversion', 'gazebo'], text=True).strip().split('.')[0]
    lib = Path(subprocess.check_output(['pkg-config', '--variable=libdir', 'gazebo'], text=True).strip())
    ros_lib = str(Path(get_package_prefix('gazebo_ros'))/'lib')
    resource = prefix/'share'/('gazebo-'+major)
    world = value('world_file') or str(share/'urdf/flat_classic.sdf')
    server = ['gzserver', '--verbose', '--pause', world]
    for plugin in ('init', 'factory', 'force_system'):
        server += ['-s', 'libgazebo_ros_'+plugin+'.so']
    server += ['--ros-args', '--params-file', str(share/'config/classic.yaml')]
    return [SetEnvironmentVariable('GAZEBO_RESOURCE_PATH', str(resource)),
        SetEnvironmentVariable('GAZEBO_MODEL_PATH', str(resource/'models')),
        SetEnvironmentVariable('GAZEBO_PLUGIN_PATH', ros_lib+':'+str(lib/('gazebo-'+major)/'plugins')),
        ExecuteProcess(cmd=server, output='screen')]
