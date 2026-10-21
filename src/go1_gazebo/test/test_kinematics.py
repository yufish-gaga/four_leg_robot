"""用独立 URDF 齐次变换、随机回环及边界案例验证解析运动学。"""
from pathlib import Path
from typing import Any

from ament_index_python.packages import get_package_share_directory
import numpy as np
import pytest
import yaml

from go1_gazebo.foot_trajectory import FootTrajectory, plan_leg
from go1_gazebo.kinematics import JointLimitViolation, LegKinematics, UnreachableTarget
from go1_gazebo.model import configuration, official_robot


def settings() -> dict[str, Any]:
    path = Path(get_package_share_directory('go1_gazebo')) / 'config/foot_trajectory.yaml'
    return yaml.safe_load(path.read_text())


def urdf_forward(leg: str, angles: np.ndarray) -> np.ndarray:
    # 不复用解析公式，以 URDF 的逐关节 Rodrigues 旋转独立计算机身坐标。
    robot = official_robot()
    transform = np.eye(4)
    for index, part in enumerate(('hip_joint', 'thigh_joint', 'calf_joint', 'foot_fixed')):
        joint = robot.find(f"joint[@name='{leg}_{part}']")
        offset = np.eye(4)
        offset[:3, 3] = np.fromstring(joint.find('origin').get('xyz'), sep=' ')
        transform = transform @ offset
        if index < 3:
            axis = np.fromstring(joint.find('axis').get('xyz'), sep=' ')
            x, y, z = axis
            skew = np.array([[0, -z, y], [z, 0, -x], [-y, x, 0]])
            rotation = np.eye(4)
            rotation[:3, :3] = np.eye(3) + np.sin(angles[index])*skew + (1-np.cos(angles[index]))*(skew@skew)
            transform = transform @ rotation
    return transform[:3, 3]


@pytest.mark.parametrize('leg', ['FR', 'FL', 'RR', 'RL'])
def test_roundtrip_and_independent_fk(leg: str) -> None:
    cfg = settings()
    model = LegKinematics.from_urdf(official_robot(), leg)
    random = np.random.default_rng(cfg['random_seed'])
    samples = random.uniform(model.limits[:, 0], model.limits[:, 1],
                             (cfg['random_configurations_per_leg'], 3))
    samples = np.vstack([samples, model.limits[:, 0], model.limits[:, 1]])
    for angles in samples:
        point = model.forward(angles)
        assert np.linalg.norm(point + model.origin - urdf_forward(leg, angles)) < cfg['roundtrip_tolerance']
        recovered = model.inverse(point, angles)
        assert np.linalg.norm(recovered-angles) < cfg['roundtrip_tolerance']
        assert np.linalg.norm(model.forward(recovered)-point) < cfg['roundtrip_tolerance']


def test_mirrored_geometry_and_hip_sign() -> None:
    # 镜像需同时反向 hip 角与横向位置，thigh、calf 的电机角不翻转。
    robot = official_robot()
    right = LegKinematics.from_urdf(robot, 'FR')
    left = LegKinematics.from_urdf(robot, 'FL')
    initial = configuration()['joints']
    q = np.array([initial[n]['initial'] for n in right.names])
    q[0] = 0.2
    mirrored = q * np.array([-1, 1, 1])
    assert np.allclose(right.forward(q)*[1, -1, 1], left.forward(mirrored))
    rear = LegKinematics.from_urdf(robot, 'RR')
    assert np.allclose(rear.forward(q), right.forward(q))


def test_invalid_unreachable_and_joint_limited_targets() -> None:
    model = LegKinematics.from_urdf(official_robot(), 'FR')
    initial = configuration()['joints']
    seed = np.array([initial[n]['initial'] for n in model.names])
    for point in ([float('nan'), 0, 0], [0, float('inf'), 0], [0, 0]):
        with pytest.raises(ValueError):
            model.inverse(point, seed)
    for point in ([0, 0, 0], [1, 0, -1]):
        with pytest.raises(UnreachableTarget):
            model.inverse(point, seed)
    with pytest.raises(JointLimitViolation):
        model.inverse(model.forward([0, 0, 0]), seed)
    with pytest.raises(JointLimitViolation):
        model.inverse(model.forward(seed), [10, 0, 0])


@pytest.mark.parametrize('leg', ['FR', 'FL', 'RR', 'RL'])
def test_jacobian_and_motion_derivatives(leg: str) -> None:
    model = LegKinematics.from_urdf(official_robot(), leg)
    initial = configuration()['joints']
    q = np.array([initial[n]['initial'] for n in model.names])
    step = 1e-5  # 数值微分测试步长，并非机型参数。
    numerical = np.column_stack([(model.forward(q+axis*step)-model.forward(q-axis*step))/(2*step) for axis in np.eye(3)])
    assert np.allclose(model.jacobian(q), numerical, atol=1e-9)
    velocity = np.array([0.01, 0.02, 0.03])
    acceleration = np.array([-0.03, 0.02, -0.01])
    speed, accel = model.derivatives(q, velocity, acceleration, settings()['maximum_jacobian_condition'])
    plus = model.forward(q+speed*step+0.5*accel*step**2)
    minus = model.forward(q-speed*step+0.5*accel*step**2)
    assert np.allclose((plus-minus)/(2*step), velocity, atol=1e-8)
    assert np.allclose((plus-2*model.forward(q)+minus)/step**2, acceleration, atol=1e-6)


@pytest.mark.parametrize('leg', ['FR', 'FL', 'RR', 'RL'])
def test_trajectory_is_continuous_and_reachable(leg: str) -> None:
    cfg = settings()
    model = LegKinematics.from_urdf(official_robot(), leg)
    joints = configuration()['joints']
    initial = np.array([joints[n]['initial'] for n in model.names])
    curve = FootTrajectory.for_leg(model, initial, cfg)
    plan = plan_leg(model, curve, initial, cfg)
    assert np.allclose(plan.positions[0], initial)
    assert np.allclose(plan.positions[-1], initial)
    assert np.allclose(plan.velocities[[0, -1]], 0, atol=1e-12)
    assert np.allclose(plan.accelerations[[0, -1]], 0, atol=1e-10)
    assert np.all(np.diff(np.rint(plan.times*1e9).astype(np.int64)) > 0)
    for time, angles in zip(plan.times, plan.positions):
        assert np.linalg.norm(model.forward(angles)-curve.evaluate(float(time))[0]) < cfg['roundtrip_tolerance']
    for cycle in range(curve.cycles):
        for edge in np.cumsum(curve.durations) + cycle*np.sum(curve.durations):
            position, velocity, acceleration = curve.evaluate(float(edge))
            assert np.linalg.norm(velocity) < 1e-10
            assert np.linalg.norm(acceleration) < 1e-8
            if 0 < edge < curve.duration:
                before = curve.evaluate(float(edge-1e-7))
                after = curve.evaluate(float(edge+1e-7))
                assert np.linalg.norm(before[0]-after[0]) < 1e-10
                assert np.linalg.norm(before[2]-after[2]) < 1e-4


def test_reject_bad_or_unreachable_trajectory() -> None:
    cfg = settings()
    model = LegKinematics.from_urdf(official_robot(), 'FR')
    joints = configuration()['joints']
    initial = np.array([joints[n]['initial'] for n in model.names])
    for durations in ([0, 1], [-1, 1], [float('nan'), 1]):
        with pytest.raises(ValueError):
            FootTrajectory(np.zeros((3, 3)), np.array(durations), 1)
    with pytest.raises(ValueError):
        FootTrajectory(np.array([[0, 0, 0], [1, 0, 0]]), np.array([1]), 1)
    cfg['stride'] = 2.0
    with pytest.raises(ValueError):
        plan_leg(model, FootTrajectory.for_leg(model, initial, cfg), initial, cfg)


@pytest.mark.parametrize('leg', ['FR', 'FL', 'RR', 'RL'])
def test_inverse_stays_continuous_across_angle_cut(leg: str) -> None:
    # thigh 穿越 atan2 的 ±π 切口时，依靠上一帧参考解保持物理角度连续。
    model = LegKinematics.from_urdf(official_robot(), leg)
    reference = np.array([0.1, 2.9, -1.7])
    for thigh in np.linspace(2.9, 3.4, 101):
        expected = np.array([0.1, thigh, -1.7])
        recovered = model.inverse(model.forward(expected), reference)
        assert np.linalg.norm(recovered-expected) < settings()['roundtrip_tolerance']
        assert np.max(np.abs(recovered-reference)) < 0.01
        reference = recovered


def test_singular_derivatives_are_rejected() -> None:
    # 足端位于髋侧偏移圆柱表面时，解析位置可达但微分映射奇异。
    model = LegKinematics.from_urdf(official_robot(), 'FR')
    calf = configuration()['joints'][model.names[2]]['initial']
    angles = np.array([0.0, np.pi/2-calf/2, calf])
    with pytest.raises(UnreachableTarget):
        model.derivatives(angles, np.zeros(3), np.zeros(3), settings()['maximum_jacobian_condition'])


@pytest.mark.parametrize('field,value', [('lift_height', 0), ('stride', -0.1), ('lateral_shift', -0.1)])
def test_reject_invalid_motion_sizes(field: str, value: float) -> None:
    cfg = settings()
    cfg[field] = value
    model = LegKinematics.from_urdf(official_robot(), 'FR')
    joints = configuration()['joints']
    initial = [joints[name]['initial'] for name in model.names]
    with pytest.raises(ValueError):
        FootTrajectory.for_leg(model, initial, cfg)


@pytest.mark.parametrize('failure,pattern', [('sample', '采样间隔'), ('speed', '关节速度'), ('step', '跳变')])
def test_plan_rejects_unsafe_discretisation(failure: str, pattern: str) -> None:
    cfg = settings()
    model = LegKinematics.from_urdf(official_robot(), 'FR')
    joints = configuration()['joints']
    initial = [joints[name]['initial'] for name in model.names]
    if failure == 'sample':
        cfg['sample_period'] = 0
    elif failure == 'speed':
        cfg['phase_seconds'] = np.asarray(cfg['phase_seconds'])*0.001
        cfg['sample_period'] *= 0.001
    else:
        cfg['maximum_joint_step'] = 1e-10
    with pytest.raises(ValueError, match=pattern):
        plan_leg(model, FootTrajectory.for_leg(model, initial, cfg), initial, cfg)
