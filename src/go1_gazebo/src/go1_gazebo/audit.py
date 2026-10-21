"""静态验收官方质量、惯量、碰撞和驱动映射；不修改上游参数。"""
import argparse
import json
from pathlib import Path
from typing import Any
import xml.etree.ElementTree as ET

import numpy as np

from go1_gazebo.model import configuration, official_robot


def joint_mapping(robot: ET.Element, cfg: dict[str, Any]) -> list[dict[str, Any]]:
    rows = []
    for index, name in enumerate(cfg['joints']):
        joint = robot.find(f"joint[@name='{name}']")
        if joint is None or joint.get('type') != 'revolute':
            raise ValueError(f'驱动映射不是旋转关节：{name}')
        limits = {k: float(v) for k, v in joint.find('limit').attrib.items()}
        axis = [float(value) for value in joint.find('axis').get('xyz').split()]
        assert np.isclose(np.linalg.norm(axis), 1)
        assert limits['lower'] < cfg['joints'][name]['initial'] < limits['upper']
        assert limits['effort'] > 0 and limits['velocity'] > 0
        rows.append({'index': index, 'joint': name, 'axis': axis, **limits,
                     'initial': cfg['joints'][name]['initial'],
                     'parent': joint.find('parent').get('link'),
                     'child': joint.find('child').get('link')})
    assert {j.get('name') for j in robot.findall('joint') if j.get('type') == 'revolute'} == set(cfg['joints'])
    return rows


def check_inertias(robot: ET.Element) -> dict[str, Any]:
    mass = 0.0
    minima = []
    for link in robot.findall('link'):
        inertial = link.find('inertial')
        if inertial is None:
            continue  # 固定的纯可视化连杆可无独立惯量，交由 SDF 合并。
        value = float(inertial.find('mass').get('value'))
        assert value > 0, link.get('name')
        inertia = {k: float(v) for k, v in inertial.find('inertia').attrib.items()}
        matrix = np.array([[inertia['ixx'], inertia['ixy'], inertia['ixz']],
                           [inertia['ixy'], inertia['iyy'], inertia['iyz']],
                           [inertia['ixz'], inertia['iyz'], inertia['izz']]])
        eig = np.linalg.eigvalsh(matrix)
        assert np.all(eig > 0), link.get('name')
        assert eig[-1] <= eig[0] + eig[1] + 1e-9, link.get('name')
        mass += value
        minima.append(float(eig[0]))
    return {'total_mass_kg': mass, 'inertial_link_count': len(minima),
            'minimum_principal_inertia': min(minima)}


def audit() -> dict[str, Any]:
    robot = official_robot()
    cfg = configuration()
    for leg in cfg['legs']:
        foot = robot.find(f"link[@name='{leg}_foot']")
        assert float(foot.find('collision/geometry/sphere').get('radius')) > 0
    shapes: dict[str, int] = {}
    for geometry in robot.findall('link/collision/geometry'):
        shape = list(geometry)[0]
        shapes[shape.tag] = shapes.get(shape.tag, 0) + 1
        for value in shape.attrib.values():
            assert all(float(number) > 0 for number in value.split()), '碰撞几何尺寸必须为正'
    return {'passed': True, **check_inertias(robot),
            'collision_shape_counts': shapes,
            'joint_mapping': joint_mapping(robot, cfg),
            'visual_mesh_uris': sorted({e.get('filename') for e in robot.iter('mesh')})}


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    args.output.write_text(json.dumps(audit(), indent=2, ensure_ascii=False) + '\n')
