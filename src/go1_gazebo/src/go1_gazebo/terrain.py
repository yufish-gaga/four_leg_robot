"""Fortress 参数化场景生成器；碰撞和显示复用相同几何，结果可离线核对。"""
import argparse
import hashlib
import json
import math
from pathlib import Path
import shutil
from typing import Any
import xml.etree.ElementTree as ET

from ament_index_python.packages import get_package_prefix, get_package_share_directory
import yaml

from go1_gazebo.terrain_config import layout, load_config, probe_points
from go1_gazebo.model import configuration


def add(parent: ET.Element, tag: str, text: str = '', **attrs: str) -> ET.Element:
    child = ET.SubElement(parent, tag, attrs)
    child.text = text or None
    return child


def terrain_box(world: ET.Element, segment: dict[str, Any], cfg: dict[str, Any]) -> None:
    # 厚度沿法向向下；坡面端点与平台精确相接，埋入面下的实体允许重叠。
    g = cfg['geometry']
    dx, dz, thickness = segment['x1']-segment['x0'], segment['z1']-segment['z0'], g['thickness']
    angle = math.atan2(dz, dx)
    x = (segment['x0']+segment['x1'])/2+math.sin(angle)*thickness/2
    z = (segment['z0']+segment['z1'])/2-math.cos(angle)*thickness/2
    model = add(world, 'model', name='terrain_'+segment['name'])
    add(model, 'static', 'true')
    add(model, 'pose', f'{x:.15g} 0 {z:.15g} 0 {-angle:.15g} 0')
    link = add(model, 'link', name='surface')
    for tag in ('collision', 'visual'):
        shape = add(link, tag, name=tag)
        box = add(add(shape, 'geometry'), 'box')
        add(box, 'size', f'{math.hypot(dx, dz):.15g} {g["width"]} {thickness}')
        if tag == 'collision':
            ode = add(add(add(shape, 'surface'), 'friction'), 'ode')
            add(ode, 'mu', str(g['friction']))
            add(ode, 'mu2', str(g['friction']))
        else:
            material = add(shape, 'material')
            add(material, 'ambient', '0.3 0.45 0.55 1')
            add(material, 'diffuse', '0.3 0.45 0.55 1')


def add_probes(world: ET.Element, data: dict[str, Any]) -> None:
    v = data['config']['validation']
    model = add(world, 'model', name='terrain_probes')
    # 固定独立探针架的坐标系；否则规范连杆随落体运动，发布的是不变的相对坐标。
    add(model, 'link', name='anchor')
    anchor = add(model, 'joint', name='anchor_fixed', type='fixed')
    add(anchor, 'parent', 'world')
    add(anchor, 'child', 'anchor')
    for i, point in enumerate(data['probes']):
        name = f'probe_{i}'
        link = add(model, 'link', name=name)
        # 探针列位于机器人外侧，避免与 Go1 在起点发生相互碰撞。
        y = (data['config']['geometry']['width']/2+data['config']['robot']['half_width'])/2
        add(link, 'pose', f'{point["x"]} {y} {point["expected_z"]+v["probe_drop"]} 0 0 0')
        inertial = add(link, 'inertial')
        add(inertial, 'mass', str(v['probe_mass']))
        inertia = add(inertial, 'inertia')
        for axis in ('ixx', 'iyy', 'izz'):
            add(inertia, axis, str(0.4*v['probe_mass']*v['probe_radius']**2))
        for tag in ('collision', 'visual'):
            sphere = add(add(add(link, tag, name=tag), 'geometry'), 'sphere')
            add(sphere, 'radius', str(v['probe_radius']))
        joint = add(model, 'joint', name=name+'_vertical', type='prismatic')
        add(joint, 'parent', 'anchor')
        add(joint, 'child', name)
        # 不加驱动力或弹簧，球体必须靠真实地形碰撞停止自由落下。
        add(add(joint, 'axis'), 'xyz', '0 0 1')
    plugin = add(model, 'plugin', filename='ignition-gazebo-pose-publisher-system',
                 name='gz::sim::systems::PosePublisher')
    for tag, value in [('publish_link_pose', 'true'), ('use_pose_vector_msg', 'true'),
                       ('update_frequency', str(data['config']['rules']['monitor_rate']))]:
        add(plugin, tag, value)


def generate(cfg: dict[str, Any], scene: str, probes: bool = False) -> tuple[str, dict[str, Any]]:
    data = layout(cfg, scene)
    # 场景几何不变，Classic 用原生 DART 和 ROS 真值插件。
    classic = configuration().get('simulator') == 'classic'
    template = Path(get_package_share_directory('go1_gazebo'))/'urdf'/('flat_classic.sdf' if classic else 'flat.sdf')
    root = ET.fromstring(template.read_text())
    world = root.find('world')
    world.remove(world.find('model'))
    world.set('name', cfg['world'])
    physics = cfg['physics']
    world.find('gravity').text = f'0 0 {-physics["gravity"]}'
    world.find('physics/max_step_size').text = str(physics['step'])
    world.find('physics/real_time_factor').text = str(physics['real_time_factor'])
    for segment in data['segments']:
        terrain_box(world, segment, cfg)
    data['probes'] = probe_points(data) if probes else []
    if probes:
        add_probes(world, data)
        if classic:
            model = world.find("model[@name='terrain_probes']")
            model.remove(model.find('plugin'))
    data['simulator'] = 'classic' if classic else 'fortress'
    ET.indent(root, space='  ')
    sdf = ET.tostring(root, encoding='unicode')+'\n'
    data['sdf_sha256'] = hashlib.sha256(sdf.encode()).hexdigest()
    return sdf, data


def save_bundle(cfg: dict[str, Any], scene: str, output: Path,
                probes: bool = False) -> dict[str, Any]:
    # 同目录中的旧结果不能与新场景混用；正式测试使用独立输出目录。
    sdf, data = generate(cfg, scene, probes)
    output.mkdir(parents=True, exist_ok=True)
    if (output/'results.json').exists():
        raise ValueError('输出目录已有 results.json，请使用新目录保留原始记录')
    data['baseline_sha256'] = snapshot_baseline(output)
    (output/'world.sdf').write_text(sdf)
    (output/'terrain.yaml').write_text(yaml.safe_dump(cfg, allow_unicode=True, sort_keys=False))
    (output/'manifest.json').write_text(json.dumps(data, indent=2, allow_nan=False)+'\n')
    return data


def snapshot_baseline(output: Path) -> dict[str, str]:
    # 地形难度与控制基线一并可追溯，避免后来调参后仍误用旧成绩。
    share = Path(get_package_share_directory('go1_gazebo'))
    baseline = output/'baseline'
    baseline.mkdir(exist_ok=True)
    hashes = {}
    for source in sorted((share/'config').glob('*.yaml')):
        shutil.copyfile(source, baseline/source.name)
        hashes['config/'+source.name] = hashlib.sha256(source.read_bytes()).hexdigest()
    for source in sorted(Path(__file__).parent.glob('*.py')):
        hashes['python/'+source.name] = hashlib.sha256(source.read_bytes()).hexdigest()
    urdf = Path(get_package_share_directory('go1_description'))/'urdf/go1.urdf'
    hashes['official_go1.urdf'] = hashlib.sha256(urdf.read_bytes()).hexdigest()
    native = Path(get_package_prefix('go1_standing_controller'))/'lib/libgo1_standing_controller.so'
    hashes['native_controller.so'] = hashlib.sha256(native.read_bytes()).hexdigest()
    return hashes


def main() -> None:
    parser = argparse.ArgumentParser(description='生成平地、独立斜坡或连续台阶的冻结场景')
    parser.add_argument('--config', type=Path)
    parser.add_argument('--scene', choices=['flat', 'slope', 'stairs', 'combined'], required=True)
    parser.add_argument('--output', type=Path, required=True)
    parser.add_argument('--probes', action='store_true')
    args = parser.parse_args()
    save_bundle(load_config(args.config), args.scene, args.output, args.probes)
