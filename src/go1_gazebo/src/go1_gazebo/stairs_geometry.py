"""台阶安全落脚区、分段越障轨迹及官方质量模型的全身重心。"""
from typing import Any
import xml.etree.ElementTree as ET

import numpy as np

from go1_gazebo.gait import smooth
from go1_gazebo.kinematics import Vector
from go1_gazebo.slope_core import pitch_rotation


def safe_landing(data: dict[str, Any], start: Vector, target: Vector,
                 maximum_stride: float, tracking_margin: float = 0.) -> Vector:
    # 踏面边缘扣除真实球半径和安全余量；不允许跳过一级台阶。
    r = data['config']['robot']
    padding = r['foot_radius']+r['edge_margin']+tracking_margin
    current = next((s for s in reversed(data['segments']) if s['x0'] <= start[0] <= s['x1']), None)
    if current is None:
        raise ValueError('no_safe_foothold')
    candidates = []
    for segment in data['segments']:
        # 先求安全踏面与可达步长的交集，理想点越界不能误删整个可达踏面。
        lower = max(segment['x0']+padding, start[0])
        upper = min(segment['x1']-padding, start[0]+maximum_stride)
        if lower > upper:
            continue
        x = float(np.clip(target[0], lower, upper))
        z = segment['z0']
        if z < current['z0'] or z-current['z0'] > data['config']['geometry']['step_height']+1e-6:
            continue
        candidates.append((abs(x-target[0]), x, z))
    if not candidates:
        raise ValueError('no_safe_foothold')
    _, x, z = min(candidates)
    result = target.copy()
    result[0], result[2] = x, z
    if abs(result[1])+padding >= data['config']['geometry']['width']/2:
        raise ValueError('foothold_outside_width')
    return result


def inverse_smooth(value: float) -> float:
    # 单调五次曲线反解仅在起脚时计算，用几何棱边位置确定净空时序。
    if value <= 0. or value >= 1.:
        return float(np.clip(value, 0., 1.))
    lower, upper = 0., 1.
    for _ in range(32):
        middle = (lower+upper)/2
        if smooth(middle) < value:
            lower = middle
        else:
            upper = middle
    return (lower+upper)/2


def clearance_timing(data: dict[str, Any], start: Vector, end: Vector,
                     cfg: dict[str, Any]) -> tuple[float, float]:
    # 跨真实立面时先达到原峰高，再越过足球半径与跟踪余量后下降。
    fall = cfg['lift_fraction']+cfg['advance_fraction']
    edges = [right['x0'] for left, right in zip(data['segments'], data['segments'][1:])
             if right['z0'] > left['z1'] and start[0] < right['x0'] < end[0]]
    if not edges:
        return 0., fall
    padding = data['config']['robot']['foot_radius']+cfg['foothold_tracking_margin']
    if end[0] <= max(edges)+padding:
        raise ValueError('no_safe_swing_clearance_interval')
    distance = end[0]-start[0]
    enter = inverse_smooth(float(np.clip((min(edges)-padding-start[0])/distance, 0., 1.)))
    leave = inverse_smooth(float(np.clip((max(edges)+padding-start[0])/distance, 0., 1.)))
    # 水平前摆须在允许触地前结束，避免落脚参考仍有切向速度而冲击支撑机身。
    advance_end = cfg['touchdown_fraction']
    advance_start = max(0., (cfg['lift_fraction']-enter*advance_end)/(1.-enter))
    fall = max(fall, advance_start+(advance_end-advance_start)*leave)
    if fall >= 1. or advance_start >= cfg['lift_fraction']:
        raise ValueError('no_safe_swing_clearance_interval')
    return advance_start, fall


def swing_point(start: Vector, end: Vector, phase: float, peak: float,
                cfg: dict[str, Any], timing: tuple[float, float]) -> Vector:
    # 水平前摆连续穿过抬脚、峰高与落脚阶段，避免原三段动作在空中两次全停。
    advance_start, fall = timing
    lift = cfg['lift_fraction']
    # 进入允许触地区间后水平速度和加速度归零，竖直下降继续保持 C2 连续。
    result = start+smooth((phase-advance_start)/(cfg['touchdown_fraction']-advance_start))*(end-start)
    if phase < lift:
        result[2] = start[2]+smooth(phase/lift)*(peak-start[2])
    elif phase < fall:
        result[2] = peak
    else:
        result[2] = peak+smooth((phase-fall)/(1.-fall))*(end[2]-peak)
    return result


def support_target(point: Vector, vertices: Vector, margin: float) -> Vector:
    # 有向边距沿“原点到中心”线段线性变化，直接求约束交集，避免每个控制周期二分 24 次。
    center = np.mean(vertices, axis=0)
    offsets = vertices-center
    polygon = vertices[np.argsort(np.arctan2(offsets[:, 1], offsets[:, 0]))]
    edges = np.roll(polygon, -1, axis=0)-polygon
    normals = np.column_stack([-edges[:, 1], edges[:, 0]])/np.maximum(np.linalg.norm(edges, axis=1)[:, None], 1e-10)
    start = np.sum(normals*(point-polygon), axis=1)
    end = np.sum(normals*(center-polygon), axis=1)
    if np.min(end) < margin:
        raise ValueError('support_triangle_too_small')
    violated = start < margin
    fraction = float(np.max((margin-start[violated])/(end[violated]-start[violated]))) if np.any(violated) else 0.
    return point+fraction*(center-point)


def continuous_support_target(point: Vector, vertices: Vector, heading: Vector,
                              distance: float, margin: float,
                              maximum_shift: float = np.inf) -> Vector:
    # 求整段前进路径共同允许的横移区间；不再沿三角形中心方向牵扯纵向位置。
    basis = heading[:2, :2]
    local = (vertices-point)@basis
    center = np.mean(local, axis=0)
    offsets = local-center
    polygon = local[np.argsort(np.arctan2(offsets[:, 1], offsets[:, 0]))]
    edges = np.roll(polygon, -1, axis=0)-polygon
    normals = np.column_stack([-edges[:, 1], edges[:, 0]])/np.maximum(np.linalg.norm(edges, axis=1)[:, None], 1e-10)
    lower, upper = -np.inf, np.inf
    for vertex, normal in zip(polygon, normals):
        # 凸支撑区只需约束线段两端，即可覆盖摆腿期间的所有中间位置。
        bound = margin+normal@vertex-min(0., normal[0]*distance)
        if abs(normal[1]) < 1e-10:
            if bound > 0.:
                return support_target(point, vertices, margin)
        elif normal[1] > 0.:
            lower = max(lower, bound/normal[1])
        else:
            upper = min(upper, bound/normal[1])
    if lower > upper:
        # 可行横移走廊不存在时仍用原安全投影，由接触和 COM 门控决定是否起脚。
        return support_target(point, vertices, margin)
    lateral = float(np.clip(0., lower, upper))
    if abs(lateral) > maximum_shift:
        # 大幅横摆时回退到带纵向调整的支撑投影，不放宽路线或 COM 验收门限。
        clipped = point+basis[:, 1]*float(np.clip(lateral, -maximum_shift, maximum_shift))
        target = support_target(clipped, vertices, margin)
        if abs((target-point)@basis[:, 1]) > maximum_shift+1e-10:
            raise ValueError('no_lateral_support_corridor')
        return target
    return point+basis[:, 1]*lateral


def transform_origin(element: ET.Element | None) -> tuple[Vector, Vector]:
    if element is None:
        return np.zeros(3), np.eye(3)
    xyz = np.fromstring(element.get('xyz', '0 0 0'), sep=' ')
    roll, pitch, yaw = np.fromstring(element.get('rpy', '0 0 0'), sep=' ')
    cr, sr, cy, sy = np.cos(roll), np.sin(roll), np.cos(yaw), np.sin(yaw)
    rx = np.array([[1., 0., 0.], [0., cr, -sr], [0., sr, cr]])
    rz = np.array([[cy, -sy, 0.], [sy, cy, 0.], [0., 0., 1.]])
    return xyz, rz@pitch_rotation(pitch)@rx


class MassModel:
    def __init__(self, robot: ET.Element, names: list[str]) -> None:
        self.names = names
        self.joints = []
        for joint in robot.findall('joint'):
            xyz, rotation = transform_origin(joint.find('origin'))
            axis = joint.find('axis')
            self.joints.append((joint.get('name'), joint.find('parent').get('link'),
                joint.find('child').get('link'), xyz, rotation,
                np.fromstring(axis.get('xyz'), sep=' ') if axis is not None else np.zeros(3)))
        self.masses = []
        for link in robot.findall('link'):
            inertial = link.find('inertial')
            if inertial is not None:
                xyz, _ = transform_origin(inertial.find('origin'))
                self.masses.append((link.get('name'), float(inertial.find('mass').get('value')), xyz))
        # 缓存关节影响的后代质量，用解析雅可比求重心速度，避免控制周期内数值差分。
        self.joint_map = {joint[0]: joint for joint in self.joints}
        parents = {joint[2]: joint for joint in self.joints}
        ancestors = []
        for name, _, _ in self.masses:
            path = set()
            while name in parents:
                joint = parents[name];path.add(joint[0]);name = joint[1]
            ancestors.append(path)
        self.descendant_weights = np.array([[mass if joint in path else 0.
            for (_, mass, _), path in zip(self.masses, ancestors)] for joint in self.names])
        self.total_mass = sum(mass for _, mass, _ in self.masses)
        self.pose_plan = self.compile_pose_plan()

    def compile_pose_plan(self) -> list[tuple[Any, ...]]:
        # URDF 拓扑与旋转轴固定，初始化时一次排序和构造 Rodrigues 矩阵。
        known = {'base'}
        pending = self.joints.copy()
        indices = {name: i for i, name in enumerate(self.names)}
        plan = []
        while pending:
            ready = [joint for joint in pending if joint[1] in known]
            if not ready:
                raise ValueError('URDF mass tree is disconnected')
            for joint in ready:
                name, parent, child, xyz, rotation, axis = joint
                a, b, c = axis
                cross = np.array([[0., -c, b], [c, 0., -a], [-b, a, 0.]])
                plan.append((parent, child, xyz, rotation, indices.get(name), cross, cross@cross))
                known.add(child)
                pending.remove(joint)
        return plan

    def center(self, q: Vector) -> Vector:
        poses = {'base': (np.zeros(3), np.eye(3))}
        # 零角固定关节直接使用已解析旋转，转子位置与质量仍全部计入。
        identity = np.eye(3)
        for parent, child, xyz, rotation, index, cross, squared in self.pose_plan:
            p, r = poses[parent]
            relative = rotation
            if index is not None:
                angle = q[index]
                motion = identity+np.sin(angle)*cross+(1-np.cos(angle))*squared
                poses[child] = (p+r@xyz, r@rotation@motion)
            else:
                poses[child] = (p+r@xyz, r@relative)
        self.poses = poses
        return sum(m*(poses[name][0]+poses[name][1]@xyz) for name, m, xyz in self.masses)/self.total_mass

    def center_state(self, q: Vector, dq: Vector) -> tuple[Vector, Vector]:
        center = self.center(q)
        points = np.array([self.poses[name][0]+self.poses[name][1]@xyz for name, _, xyz in self.masses])
        axes, origins = [], []
        for name in self.names:
            _, parent, _, xyz, rotation, axis = self.joint_map[name]
            p, r = self.poses[parent]
            axes.append(r@rotation@axis);origins.append(p+r@xyz)
        # 每个转动关节对所有后代质量点的速度贡献为 axis × lever，再按总质量归一。
        offsets = self.descendant_weights@points-self.descendant_weights.sum(axis=1)[:, None]*origins
        jacobian = np.cross(axes, offsets)/self.total_mass
        return center, np.asarray(dq)@jacobian
