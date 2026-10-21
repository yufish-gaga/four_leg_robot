"""将官方模型适配为 ROS 2 Humble 的 Gazebo Classic 11 插件。"""
from pathlib import Path
from typing import Any
import xml.etree.ElementTree as ET

from ament_index_python.packages import get_package_share_directory

from go1_gazebo.model import element


def adapt_classic(robot: ET.Element, cfg: dict[str, Any]) -> None:
    # 只切换仿真接口，保留全部官方惯量、碰撞、关节限位和 effort 控制器。
    for mesh in robot.findall('.//mesh'):
        uri = mesh.get('filename', '')
        if uri.startswith('package://'):
            package, relative = uri.removeprefix('package://').split('/', 1)
            mesh.set('filename', (Path(get_package_share_directory(package))/relative).as_uri())
    robot.find('ros2_control/hardware/plugin').text = 'gazebo_ros2_control/GazeboSystem'
    control = robot.find('ros2_control')
    for sensor in list(control.findall('sensor')):
        control.remove(sensor)
    for gazebo in robot.findall('gazebo'):
        for plugin in list(gazebo.findall('plugin')):
            if plugin.get('filename') == 'gz_ros2_control-system':
                plugin.set('name', 'gazebo_ros2_control')
                plugin.set('filename', 'libgazebo_ros2_control.so')
                plugin.find('robot_param_node').text = f'/{cfg["namespace"]}/robot_state_publisher'
                for tag in ('position_proportional_gain',):
                    plugin.remove(plugin.find(tag))
            elif plugin.get('filename', '').startswith('ignition-gazebo-'):
                gazebo.remove(plugin)
        for sensor in gazebo.findall('sensor'):
            adapt_sensor(sensor, cfg)


def adapt_sensor(sensor: ET.Element, cfg: dict[str, Any]) -> None:
    # Classic 原生 ROS 插件直接发布传感器结果，不加载 Ignition 系统或渲染插件。
    if sensor.get('type') == 'imu':
        plugin = element(sensor, 'plugin', name='classic_imu', filename='libgazebo_ros_imu_sensor.so')
        ros = element(plugin, 'ros')
        element(ros, 'namespace', '/'+cfg['namespace'])
        element(ros, 'remapping', '~/out:=imu')
        element(plugin, 'frame_name', 'imu_link')
        element(plugin, 'initial_orientation_as_reference', 'false')
        # 明确无噪声基线，避免 Classic 插件读取不存在的噪声通道。
        imu = element(sensor, 'imu')
        for group in ('angular_velocity', 'linear_acceleration'):
            parent = element(imu, group)
            for axis in ('x', 'y', 'z'):
                noise = element(element(parent, axis), 'noise', type='gaussian')
                element(noise, 'mean', 0.)
                element(noise, 'stddev', 0.)
    elif sensor.get('type') == 'contact':
        topic = sensor.findtext('topic')
        plugin = element(sensor, 'plugin', name=sensor.get('name')+'_ros', filename='libgazebo_ros_bumper.so')
        ros = element(plugin, 'ros')
        element(ros, 'namespace', '/'+cfg['namespace'])
        element(ros, 'remapping', 'bumper_states:='+topic.replace('/'+cfg['namespace']+'/', 'classic/'))
        element(plugin, 'frame_name', 'world')
