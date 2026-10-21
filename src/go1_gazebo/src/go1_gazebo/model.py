"""在运行时适配官方 URDF；目标版本为 Fortress 6.18 / gz_ros2_control 0.7。"""
from pathlib import Path
from typing import Any
import xml.etree.ElementTree as ET

from ament_index_python.packages import get_package_share_directory
import yaml


def configuration() -> dict[str, Any]:
    # 参数统一由包内 YAML 提供。
    path = Path(get_package_share_directory('go1_gazebo')) / 'config/simulation.yaml'
    return yaml.safe_load(path.read_text())


def official_robot() -> ET.Element:
    path = Path(get_package_share_directory('go1_description')) / 'urdf/go1.urdf'
    return ET.parse(path).getroot()


def element(parent: ET.Element, tag: str, text: object = '', **attrs: str) -> ET.Element:
    child = ET.SubElement(parent, tag, attrs)
    if text != '':
        child.text = str(text)
    return child


def remove_legacy(robot: ET.Element) -> None:
    # 仅替换 ROS 1 / Classic 扩展，保留原始连杆动力学与几何。
    adapt_visual_materials(robot)
    for child in list(robot):
        if child.tag in ('gazebo', 'transmission'):
            robot.remove(child)
    for link in robot.findall('link'):
        for index, collision in enumerate(link.findall('collision')):
            collision.set('name', f'{link.get("name")}_collision_{index}')


def adapt_visual_materials(robot: ET.Element) -> None:
    # Classic 材质脚本改为官方 URDF 已有的颜色，避免删除扩展后所有腿变白。
    for source in robot.findall('gazebo'):
        legacy = source.findtext('material')
        if legacy is None:
            continue
        name = 'grey' if legacy == 'Gazebo/DarkGrey' else legacy.removeprefix('Gazebo/').lower()
        color = robot.find(f"material[@name='{name}']/color")
        link = robot.find(f"link[@name='{source.get('reference')}']")
        # 官方文件还含已注释 stick_link 的旧扩展，不为不存在的连杆创建显示体。
        if link is None:
            continue
        if color is None:
            raise ValueError(f'无法转换官方显示材质：{legacy}')
        for visual in link.findall('visual'):
            old = visual.find('material')
            if old is not None:
                visual.remove(old)
            element(visual, 'material', name=name)


def add_control(robot: ET.Element, cfg: dict[str, Any], controllers: Path) -> None:
    driven = {j.get('name') for j in robot.findall('joint') if j.get('type') == 'revolute'}
    if driven != set(cfg['joints']):
        raise ValueError('控制配置必须恰好覆盖官方模型全部驱动关节')
    control = element(robot, 'ros2_control', name='Go1System', type='system')
    element(element(control, 'hardware'), 'plugin', 'gz_ros2_control/GazeboSimSystem')
    ns = cfg['namespace']
    for name, settings in cfg['joints'].items():
        source = robot.find(f"joint[@name='{name}']")
        if source is None or source.find('limit') is None:
            raise ValueError(f'配置中存在未知驱动关节：{name}')
        limits = source.find('limit').attrib
        initial = float(settings['initial'])
        if not float(limits['lower']) <= initial <= float(limits['upper']):
            raise ValueError(f'初始目标超出关节限位：{name}')
        joint = element(control, 'joint', name=name)
        # 阶段 4 独占 effort 接口，避免位置伺服与 ROS PD 同时驱动。
        mode = cfg.get('command_interface', 'position')
        if mode not in ('position', 'effort'):
            raise ValueError('仅支持 position 或 effort 驱动接口')
        command = element(joint, 'command_interface', name=mode)
        lower, upper = (limits['lower'], limits['upper']) if mode == 'position' else (-float(limits['effort']), float(limits['effort']))
        element(command, 'param', lower, name='min')
        element(command, 'param', upper, name='max')
        position = element(joint, 'state_interface', name='position')
        element(position, 'param', initial, name='initial_value')
        element(joint, 'state_interface', name='velocity')
        effort = element(joint, 'state_interface', name='effort')
        element(effort, 'param', 0.0, name='initial_value')
    # 让控制插件识别同一 IMU，实际 ROS 传感器话题仍统一走桥接层。
    imu = element(control, 'sensor', name='imu')
    for group in ('orientation', 'angular_velocity', 'linear_acceleration'):
        for axis in ('x', 'y', 'z', 'w') if group == 'orientation' else ('x', 'y', 'z'):
            element(imu, 'state_interface', name=f'{group}.{axis}')
    plugin = element(element(robot, 'gazebo'), 'plugin',
                     name='gz_ros2_control::GazeboSimROS2ControlPlugin',
                     filename='gz_ros2_control-system')
    element(plugin, 'parameters', controllers)
    # Humble 0.7 会自行拼接命名空间，此处必须使用相对节点名。
    element(plugin, 'robot_param_node', 'robot_state_publisher')
    element(plugin, 'position_proportional_gain', cfg['position_proportional_gain'])
    element(plugin, 'hold_joints', 'true')
    element(element(plugin, 'ros'), 'namespace', f'/{ns}')


def add_sensors(robot: ET.Element, cfg: dict[str, Any]) -> None:
    # 保留固定传感器与足端连杆，防止 URDF 转 SDF 后接触引用被合并改名。
    element(element(robot, 'gazebo', reference='imu_joint'), 'preserveFixedJoint', 'true')
    imu = element(element(robot, 'gazebo', reference='imu_link'), 'sensor',
                  name='imu', type='imu')
    element(imu, 'always_on', 'true')
    element(imu, 'update_rate', cfg['imu_rate'])
    element(imu, 'topic', f'/{cfg["namespace"]}/imu')
    for leg in cfg['legs']:
        element(element(robot, 'gazebo', reference=f'{leg}_foot_fixed'),
                'preserveFixedJoint', 'true')
        foot = element(robot, 'gazebo', reference=f'{leg}_foot')
        element(foot, 'mu1', cfg['foot_friction'])
        element(foot, 'mu2', cfg['foot_friction'])
        sensor = element(foot, 'sensor', name=f'{leg}_contact', type='contact')
        element(sensor, 'always_on', 'true')
        element(sensor, 'update_rate', cfg['contact_rate'])
        topic = f'/{cfg["namespace"]}/contacts/{leg}'
        element(sensor, 'topic', topic)
        contact = element(sensor, 'contact')
        # libsdformat12 会给 URDF 的具名碰撞附加 _collision 后缀。
        element(contact, 'collision', f'{leg}_foot_collision_0_collision')
        element(contact, 'topic', topic)
    if cfg.get('collision_monitor', False):
        add_collision_monitors(robot, cfg)
    odom = element(element(robot, 'gazebo'), 'plugin',
                   name='gz::sim::systems::OdometryPublisher',
                   filename='ignition-gazebo-odometry-publisher-system')
    element(odom, 'odom_publish_frequency', cfg['odometry_rate'])
    element(odom, 'odom_frame', 'world')
    element(odom, 'robot_base_frame', 'base')
    element(odom, 'dimensions', 3)


def add_collision_monitors(robot: ET.Element, cfg: dict[str, Any]) -> None:
    # 台阶专用非足端接触传感器；普通平地/斜坡入口保持原模型生成路径。
    links = ['trunk']+[f'{leg}_{part}' for leg in cfg['legs'] for part in ('thigh', 'calf')]
    for link in links:
        sensor = element(element(robot, 'gazebo', reference=link), 'sensor',
                         name=link+'_obstacle_contact', type='contact')
        element(sensor, 'always_on', 'true')
        element(sensor, 'update_rate', cfg['contact_rate'])
        topic = f'/{cfg["namespace"]}/collisions/{link}'
        element(sensor, 'topic', topic)
        contact = element(sensor, 'contact')
        # trunk 合并到无质量 base 后，传感器随迁但碰撞引用需使用最终名称。
        collision = 'base_fixed_joint_lump__trunk_collision_0_collision' if link == 'trunk' else link+'_collision_0_collision'
        element(contact, 'collision', collision)
        element(contact, 'topic', topic)


def robot_description(cfg: dict[str, Any], controllers: Path, fixture: bool) -> str:
    robot = official_robot()
    remove_legacy(robot)
    add_control(robot, cfg, controllers)
    add_sensors(robot, cfg)
    # 自由机身启用自碰撞；悬挂极限验收隔离碰撞，以检查官方完整关节区间。
    for link in robot.findall('link'):
        element(element(robot, 'gazebo', reference=link.get('name')),
                'selfCollide', str(cfg['self_collision'] and not fixture).lower())
    poses = element(element(robot, 'gazebo'), 'plugin',
                    name='gz::sim::systems::PosePublisher',
                    filename='ignition-gazebo-pose-publisher-system')
    element(poses, 'publish_link_pose', 'true')
    element(poses, 'publish_model_pose', 'true')
    element(poses, 'use_pose_vector_msg', 'true')
    if fixture:
        # 悬挂模式仅用于逐关节验收，正常场景不添加世界固定关节。
        element(robot, 'link', name='world')
        joint = element(robot, 'joint', name='test_fixture', type='fixed')
        element(joint, 'parent', link='world')
        element(joint, 'child', link='base')
    if cfg.get('simulator') == 'classic':
        # Classic 只替换仿真接口，MIT 参考步态和原生 PD 继续共用。
        from go1_gazebo.classic_model import adapt_classic
        adapt_classic(robot, cfg)
    return ET.tostring(robot, encoding='unicode')


def validate_targets(positions: dict[str, float], cfg: dict[str, Any]) -> None:
    # 在发布边界检查完整映射及官方限位，拒绝 NaN 和越界目标。
    import math

    if set(positions) != set(cfg['joints']):
        raise ValueError('目标必须恰好包含统一映射中的全部关节')
    robot = official_robot()
    for name, value in positions.items():
        limits = robot.find(f"joint[@name='{name}']/limit").attrib
        if not math.isfinite(value) or not float(limits['lower']) <= value <= float(limits['upper']):
            raise ValueError(f'关节目标非有限或越界：{name}')
