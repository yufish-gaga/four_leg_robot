"""阶段 3 采集与独立误差计算；原始回调只缓存数据。"""
import csv
from pathlib import Path
from typing import Any

import numpy as np
from sensor_msgs.msg import JointState
from tf2_msgs.msg import TFMessage

from go1_gazebo.foot_trajectory import FootTrajectory, JointPlan
from go1_gazebo.kinematics import LegKinematics
from go1_gazebo.probe import Probe


def seconds(stamp: Any) -> float:
    return stamp.sec + stamp.nanosec * 1e-9


class TrajectoryProbe(Probe):
    def __init__(self, cfg: dict[str, Any]) -> None:
        super().__init__(cfg)
        self.recording = False
        self.joint_records: list[JointState] = []
        self.pose_records: list[TFMessage] = []

    def on_joints(self, message: JointState) -> None:
        super().on_joints(message)
        if self.recording:
            self.joint_records.append(message)

    def on_poses(self, message: TFMessage) -> None:
        super().on_poses(message)
        if self.recording:
            self.pose_records.append(message)

    def begin(self) -> None:
        self.joint_records.clear()
        self.pose_records.clear()
        self.recording = True


def aligned_rows(probe: TrajectoryProbe, model: LegKinematics, curve: FootTrajectory,
                 start: float, cfg: dict[str, Any], homes: dict[str, np.ndarray]) -> tuple[np.ndarray, float]:
    joints = sorted(probe.joint_records, key=lambda m: seconds(m.header.stamp))
    if not joints:
        raise ValueError('没有采集到关节状态')
    stamps = np.array([seconds(m.header.stamp) for m in joints])
    leg = model.names[0].split('_')[0]
    rows, other_errors = [], []
    for message in probe.pose_records:
        poses = {t.child_frame_id.split('/')[-1]: t for t in message.transforms
                 if t.header.frame_id == probe.cfg['model_name']}
        foot = poses.get(f'{leg}_foot')
        if foot is None:
            continue
        stamp = seconds(foot.header.stamp)
        time = stamp-start
        if not 0 <= time <= curve.duration:
            continue
        index = int(np.searchsorted(stamps, stamp))
        nearest = min((max(0, index-1), min(len(stamps)-1, index)), key=lambda i: abs(stamps[i]-stamp))
        if abs(stamps[nearest]-stamp) > cfg['maximum_joint_pose_time_error']:
            continue
        desired = model.origin + curve.evaluate(time)[0]
        p = foot.transform.translation
        actual = np.array([p.x, p.y, p.z])
        values = dict(zip(joints[nearest].name, joints[nearest].position))
        fk = model.origin + model.forward([values[name] for name in model.names])
        rows.append([time, *desired, *actual, *fk, np.linalg.norm(actual-desired), np.linalg.norm(actual-fk)])
        for key, home in homes.items():
            if key != leg and f'{key}_foot' in poses:
                p = poses[f'{key}_foot'].transform.translation
                other_errors.append(float(np.linalg.norm(np.array([p.x, p.y, p.z])-home)))
    if not rows or not other_errors:
        raise ValueError('缺少对齐的足端真值或其余腿数据')
    return np.array(rows), max(other_errors)


def joint_continuity(probe: TrajectoryProbe, start: float, duration: float) -> dict[str, float]:
    records = [m for m in probe.joint_records if start <= seconds(m.header.stamp) <= start+duration]
    stamps = np.array([seconds(m.header.stamp) for m in records])
    names = list(probe.cfg['joints'])
    values = np.array([[dict(zip(m.name, m.position))[name] for name in names] for m in records])
    if len(values) < 2 or not np.all(np.isfinite(values)):
        raise ValueError('缺少有效关节连续性数据')
    return {'maximum_observed_joint_step': float(np.max(np.abs(np.diff(values, axis=0)))),
            'maximum_joint_sample_gap': float(np.max(np.diff(stamps)))}


def analyse(probe: TrajectoryProbe, model: LegKinematics, curve: FootTrajectory,
            plan: JointPlan, start: float, cfg: dict[str, Any],
            homes: dict[str, np.ndarray], output: Path) -> dict[str, Any]:
    rows, other_error = aligned_rows(probe, model, curve, start, cfg, homes)
    continuity = joint_continuity(probe, start, curve.duration)
    maximum_error = float(np.max(rows[:, -2]))
    rmse = float(np.sqrt(np.mean(rows[:, -2]**2)))
    fk_error = float(np.max(rows[:, -1]))
    gap = float(np.max(np.diff(rows[:, 0]))) if len(rows) > 1 else float('inf')
    checks = {
        'samples': len(rows) >= cfg['minimum_samples'],
        'tracking': maximum_error <= cfg['maximum_tracking_error'] and rmse <= cfg['maximum_tracking_rmse'],
        'independent_fk': fk_error <= cfg['maximum_fk_pose_error'],
        'other_feet_held': other_error <= cfg['maximum_other_foot_error'],
        'time_coverage': max(gap, rows[0, 0], curve.duration-rows[-1, 0]) <= cfg['maximum_sample_gap'],
        'no_jumps': continuity['maximum_observed_joint_step'] <= cfg['maximum_joint_step'],
        'joint_samples': continuity['maximum_joint_sample_gap'] <= cfg['maximum_sample_gap'],
    }
    with output.open('w', newline='') as handle:
        writer = csv.writer(handle)
        writer.writerow(['time', 'desired_x', 'desired_y', 'desired_z', 'actual_x', 'actual_y', 'actual_z',
                         'fk_x', 'fk_y', 'fk_z', 'tracking_error', 'fk_pose_error'])
        writer.writerows(rows.tolist())
    return {'passed': all(checks.values()), 'checks': checks, 'samples': len(rows),
            'maximum_tracking_error': maximum_error, 'tracking_rmse': rmse,
            'maximum_fk_pose_error': fk_error, 'maximum_other_foot_error': other_error,
            'maximum_pose_sample_gap': gap, **continuity,
            'maximum_planned_joint_step': float(np.max(np.abs(np.diff(plan.positions, axis=0)))),
            'maximum_planned_joint_velocity': float(np.max(np.abs(plan.velocities))),
            'maximum_planned_joint_acceleration': float(np.max(np.abs(plan.accelerations)))}
