"""验收不变量：保留动力学、完整驱动接口、传感器及输入边界。"""
from pathlib import Path
import xml.etree.ElementTree as ET
import subprocess

from ament_index_python.packages import get_package_share_directory
import pytest

from go1_gazebo.audit import audit
from go1_gazebo.fetch_meshes import valid
from go1_gazebo.model import configuration, official_robot, robot_description, validate_targets


def adapted(fixture: bool = False) -> ET.Element:
    # 与实际 launch 共用生成入口，覆盖运行时配置的适配结果。
    share = Path(get_package_share_directory('go1_gazebo'))
    return ET.fromstring(robot_description(configuration(), share / 'config/controllers.yaml', fixture))


def test_model_physics_and_interfaces() -> None:
    cfg = configuration()
    original = official_robot()
    result = adapted()
    assert audit()['passed']
    assert len(result.findall('ros2_control/joint')) == 12
    assert not result.findall('transmission')
    # 两代后端共享物理模型，但控制插件和参数服务节点名不同。
    classic = cfg.get('simulator') == 'classic'
    assert result.find('gazebo/plugin/robot_param_node').text == ('/go1/robot_state_publisher' if classic else 'robot_state_publisher')
    assert result.find('ros2_control/hardware/plugin').text == ('gazebo_ros2_control/GazeboSystem' if classic else 'gz_ros2_control/GazeboSimSystem')
    for link in original.findall('link'):
        changed = result.find(f"link[@name='{link.get('name')}']")
        assert ET.tostring(link.find('inertial')) == ET.tostring(changed.find('inertial')) if link.find('inertial') is not None else changed.find('inertial') is None
        for before, after in zip(link.findall('collision'), changed.findall('collision'), strict=True):
            assert ET.tostring(before.find('geometry')) == ET.tostring(after.find('geometry'))
        # 显示修复必须仍使用原网格、比例及局部姿态。
        for before, after in zip(link.findall('visual'), changed.findall('visual'), strict=True):
            if classic and after.find('geometry/mesh') is not None:
                # Classic 解析成同一官方网格的本机 URI，网格和缩放均不能更换。
                mesh = after.find('geometry/mesh')
                assert Path(mesh.get('filename').removeprefix('file://')).is_file()
                mesh.set('filename', before.find('geometry/mesh').get('filename'))
            assert ET.tostring(before.find('geometry')) == ET.tostring(after.find('geometry'))
            assert ET.tostring(before.find('origin')) == ET.tostring(after.find('origin'))
    for leg in cfg['legs']:
        assert result.find(f"gazebo[@reference='{leg}_foot_fixed']/preserveFixedJoint").text == 'true'
        assert result.find(f"gazebo[@reference='{leg}_foot']/sensor/contact/collision").text == f'{leg}_foot_collision_0_collision'
    assert result.find("gazebo[@reference='imu_link']/sensor").get('type') == 'imu'
    assert result.find("joint[@name='test_fixture']") is None
    assert adapted(True).find("joint[@name='test_fixture']") is not None


def test_classic_leg_material_survives_conversion(tmp_path: Path) -> None:
    # 回归所有腿变白的问题，并核对真实 SDF 转换结果，防止只在 URDF 中正确。
    robot = adapted()
    for leg in configuration()['legs']:
        for part in ('hip', 'thigh', 'foot'):
            material = robot.find(f"link[@name='{leg}_{part}']/visual/material")
            assert material.get('name') == 'grey'
    path = tmp_path/'robot.urdf'
    path.write_text(ET.tostring(robot, encoding='unicode'))
    result = subprocess.run(['ign', 'sdf', '-p', str(path)], capture_output=True,
                            text=True, timeout=10, check=True)
    sdf = ET.fromstring(result.stdout)
    for leg in configuration()['legs']:
        assert sdf.find(f"model/link[@name='{leg}_thigh']/visual/material/ambient").text == '0.25 0.25 0.25 1'


@pytest.mark.parametrize('bad_value', [float('nan'), float('inf'), -100.0, 100.0])
def test_reject_invalid_target(bad_value: float) -> None:
    cfg = configuration()
    positions = {name: settings['initial'] for name, settings in cfg['joints'].items()}
    validate_targets(positions, cfg)
    positions[next(iter(positions))] = bad_value
    with pytest.raises(ValueError):
        validate_targets(positions, cfg)


def test_incomplete_and_invalid_initial_configuration() -> None:
    cfg = configuration()
    with pytest.raises(ValueError):
        validate_targets({}, cfg)
    first = next(iter(cfg['joints']))
    cfg['joints'][first]['initial'] = 100
    with pytest.raises(ValueError):
        robot_description(cfg, Path('config/controllers.yaml'), False)
    cfg['joints'].pop(first)
    with pytest.raises(ValueError):
        robot_description(cfg, Path('config/controllers.yaml'), False)


def test_assets_match_upstream() -> None:
    import json

    root = Path(get_package_share_directory('go1_description'))
    manifest = json.loads((root / 'upstream_manifest.json').read_text())
    assert all(valid(root / entry['path'], entry) for entry in manifest['files'])


def test_converted_contact_references(tmp_path: Path) -> None:
    # 真实运行 URDF→SDF 转换，防止仅在 XML 里看似正确、仿真却无接触数据。
    path = tmp_path / 'robot.urdf'
    path.write_text(ET.tostring(adapted(), encoding='unicode'))
    result = subprocess.run(['ign', 'sdf', '-p', str(path)],
                            capture_output=True, text=True, timeout=10, check=True)
    sdf = ET.fromstring(result.stdout)
    for leg in configuration()['legs']:
        link = sdf.find(f"model/link[@name='{leg}_foot']")
        names = {c.get('name') for c in link.findall('collision')}
        assert link.find('sensor/contact/collision').text in names
