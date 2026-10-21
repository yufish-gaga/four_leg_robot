"""已知直线地形的尺寸、剖面与边界；不依赖 ROS 或仿真内核。"""
import copy
import math
from pathlib import Path
from typing import Any

import yaml
from ament_index_python.packages import get_package_share_directory

from go1_gazebo.kinematics import LegKinematics
from go1_gazebo.model import configuration, official_robot


def load_config(path: Path | None = None) -> dict[str, Any]:
    # 参数只从 YAML 进入，拒绝 NaN、负尺寸及落脚余量不足的场景。
    path = path or Path(get_package_share_directory('go1_gazebo'))/'config/terrain.yaml'
    cfg = yaml.safe_load(path.read_text())
    for section in ('physics', 'geometry', 'robot', 'rules', 'validation', 'smoke'):
        for key, value in cfg[section].items():
            values = value if isinstance(value, list) else [value]
            if not all(isinstance(v, (int, float)) and not isinstance(v, bool)
                       and math.isfinite(v) for v in values):
                raise ValueError(f'非有限数值：{section}.{key}')
            if key != 'spawn' and any(v <= 0 for v in values):
                raise ValueError(f'参数必须为正：{section}.{key}')
    g, r, rules, v = (cfg[k] for k in ('geometry', 'robot', 'rules', 'validation'))
    if not isinstance(g['step_count'], int) or not 0 < g['slope_angle_deg'] < 45:
        raise ValueError('阶数必须为正整数，坡度须在 (0,45) 度')
    if len(r['spawn']) != 3 or cfg['world'] != 'flat':
        raise ValueError('出生点必须为 xyz；Fortress 桥接世界名固定为 flat')
    if g['width']/2 <= r['half_width']+r['edge_margin']+rules['zone_half_width']:
        raise ValueError('路线宽度不足以容纳机身、目标区及边缘余量')
    if g['tread_depth'] <= 2*(r['foot_radius']+r['edge_margin']):
        raise ValueError('踏面没有可用的足端落脚区')
    if g['platform_length']/2 <= r['half_length']+r['edge_margin']+rules['goal_half_length']:
        raise ValueError('终点平台不足以容纳完整机器人')
    if v['seam_offset'] <= v['probe_radius'] or rules['goal_hold'] >= rules['timeout']:
        raise ValueError('探针需避开棱边，终点保持须短于任务超时')
    if (rules['goal_minimum_contacts'] not in (1, 2, 3, 4)
            or rules['goal_maximum_tilt'] >= rules['maximum_tilt']):
        raise ValueError('终点接触数应为 1～4，停稳姿态应严于跌倒阈值')
    return cfg


def layout(cfg: dict[str, Any], scene: str) -> dict[str, Any]:
    # 每段描述上表面；相邻 x 精确共边，台阶保留有意设置的竖直阶高。
    if scene == 'combined':
        return combined_layout(cfg)
    g, r, rules = cfg['geometry'], cfg['robot'], cfg['rules']
    a, start = g['approach_length'], -g['rear_length']
    segments = [dict(name='approach', x0=start, x1=a, z0=0., z1=0.)]
    if scene == 'flat':
        segments = [dict(name='flat', x0=start, x1=g['flat_end'], z0=0., z1=0.)]
        finish = g['flat_finish']
    elif scene == 'slope':
        angle = math.radians(g['slope_angle_deg'])
        end, top = a+g['slope_length']*math.cos(angle), g['slope_length']*math.sin(angle)
        segments += [dict(name='ramp', x0=a, x1=end, z0=0., z1=top),
                     dict(name='platform', x0=end, x1=end+g['platform_length'], z0=top, z1=top)]
        finish = end+g['platform_length']/2
    elif scene == 'stairs':
        for i in range(g['step_count']):
            x, z = a+i*g['tread_depth'], (i+1)*g['step_height']
            segments.append(dict(name=f'step_{i+1}', x0=x, x1=x+g['tread_depth'], z0=z, z1=z))
        end, top = segments[-1]['x1'], segments[-1]['z1']
        segments.append(dict(name='platform', x0=end, x1=end+g['platform_length'], z0=top, z1=top))
        finish = end+g['platform_length']/2
    else:
        raise ValueError(f'未知场景：{scene}')
    bounds = [start+r['half_length']+r['edge_margin'],
              segments[-1]['x1']-r['half_length']-r['edge_margin'],
              -g['width']/2+r['half_width']+r['edge_margin'],
              g['width']/2-r['half_width']-r['edge_margin']]
    result = dict(scene=scene, config=copy.deepcopy(cfg), segments=segments, bounds=bounds,
                  start=[r['spawn'][0], r['spawn'][1]], finish=[finish, 0.],
                  usable_tread=g['tread_depth']-2*(r['foot_radius']+r['edge_margin']))
    if not inside(result['start'], bounds) or not inside([finish+rules['goal_half_length'], 0.], bounds):
        raise ValueError('出生点或终点区超出安全边界')
    if not all(inside([r['spawn'][0]+sign*rules['start_half_length'], r['spawn'][1]], bounds)
               for sign in (-1, 1)):
        raise ValueError('起点区超出安全边界')
    if abs(r['spawn'][1])+r['half_width']+r['edge_margin'] >= g['width']/2:
        raise ValueError('出生点横向余量不足')
    if r['spawn'][0]+r['half_length']+r['edge_margin'] >= segments[0]['x1']:
        raise ValueError('出生机器人跨入障碍区')
    if min(s['x1']-s['x0'] for s in segments) <= 2*cfg['validation']['seam_offset']:
        raise ValueError('地形段太短，接缝探针没有独立采样区')
    validate_spawn(cfg)
    return result


def combined_layout(cfg: dict[str, Any]) -> dict[str, Any]:
    # 两个已验证剖面在顶部平台后拼接，台阶整体平移且保留真实竖直立面。
    slope, stairs = layout(cfg, 'slope'), layout(cfg, 'stairs')
    transfer = slope['segments'][-1]
    transfer['name'] = 'transfer'
    dx = transfer['x1']-cfg['geometry']['approach_length']
    dz = transfer['z1']
    tail = stairs['segments'][1:]
    for segment in tail:
        for key in ('x0', 'x1'):
            segment[key] += dx
        for key in ('z0', 'z1'):
            segment[key] += dz
    stairs.update(scene='combined', segments=slope['segments']+tail,
                  finish=[stairs['finish'][0]+dx, 0.])
    stairs['bounds'][1] += dx
    return stairs


def validate_spawn(cfg: dict[str, Any]) -> None:
    # 用官方 URDF 与实际初始角核对足底净空和保守包络，不凭配置自证安全。
    robot, sim, r = official_robot(), configuration(), cfg['robot']
    for leg in sim['legs']:
        model = LegKinematics.from_urdf(robot, leg)
        angles = [sim['joints'][f'{leg}_{joint}_joint']['initial'] for joint in ('hip', 'thigh', 'calf')]
        foot = model.forward(angles)+model.origin
        radius = float(robot.find(f"link[@name='{leg}_foot']/collision/geometry/sphere").get('radius'))
        if abs(radius-r['foot_radius']) > 1e-9:
            raise ValueError('规则中的足端半径与官方碰撞球不一致')
        if (r['spawn'][2]+foot[2]-radius < r['spawn_clearance']
                or abs(foot[0])+radius >= r['half_length'] or abs(foot[1])+radius >= r['half_width']):
            raise ValueError('出生足底净空或机器人包络不足')


def inside(point: list[float], bounds: list[float]) -> bool:
    return bounds[0] <= point[0] <= bounds[1] and bounds[2] <= point[1] <= bounds[3]


def height(data: dict[str, Any], x: float) -> float:
    # 共边采用右侧高度，台阶棱边不伪造连续坡面。
    for s in reversed(data['segments']):
        if s['x0'] <= x <= s['x1']:
            return s['z0']+(x-s['x0'])*(s['z1']-s['z0'])/(s['x1']-s['x0'])
    raise ValueError('查询点位于地形之外')


def probe_points(data: dict[str, Any]) -> list[dict[str, float]]:
    # 中部检查尺寸，共边两侧检查漏缝；探针保持竖直以隔离滚动影响。
    v = data['config']['validation']
    points = []
    for s in data['segments']:
        slope = (s['z1']-s['z0'])/(s['x1']-s['x0'])
        for x in (s['x0']+v['seam_offset'], (s['x0']+s['x1'])/2, s['x1']-v['seam_offset']):
            points.append(dict(x=x, expected_z=height(data, x)+v['probe_radius']*math.sqrt(1+slope*slope)))
    return points
