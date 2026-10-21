"""基于实际关节/机身反馈和独立接触事件，统计支撑期运动与姿态。"""
from typing import Any

import numpy as np

from go1_gazebo.terrain_config import height
from go1_gazebo.slope_core import gradient


def stance_slip(rows: list[dict[str, Any]], cfg: dict[str, Any]) -> dict[str, Any]:
    # 只统计规划支撑且实际触地的连续窗口，排除触地瞬态及摆腿轨迹。
    distances = []
    per_leg = []
    for leg in range(4):
        windows: list[list[dict[str, Any]]] = []
        current: list[dict[str, Any]] = []
        for row in rows:
            if row['planned_contacts'][leg] and row['contacts'][leg]:
                current.append(row)
            elif current:
                windows.append(current)
                current = []
        if current:
            windows.append(current)
        values = []
        for window in windows:
            stable = [r for r in window if r['time']-window[0]['time'] >= cfg['slip_contact_guard']]
            if len(stable) < 2 or stable[-1]['time']-stable[0]['time'] < cfg['slip_minimum_window']:
                continue
            positions = np.array([r['actual_feet'][leg] for r in stable])
            values.append(float(np.max(np.linalg.norm(positions-positions[0], axis=1))))
        per_leg.append(dict(windows=len(values), maximum=max(values, default=0.)))
        distances.extend(values)
    return dict(windows=len(distances), maximum=max(distances, default=0.),
        p95=float(np.percentile(distances, 95)) if distances else 0.,
        slip_fraction=float(np.mean(np.array(distances) > cfg['slip_event_distance'])) if distances else 0.,
        per_leg=per_leg, source='joint_fk_plus_odometry_with_contact_events')


def motion_metrics(rows: list[dict[str, Any]], data: dict[str, Any],
                   velocity: float, cfg: dict[str, Any]) -> dict[str, Any]:
    positions = np.array([r['position'] for r in rows])
    surface = np.array([height(data, float(p[0])) for p in positions])
    foot_clearances = []
    radius = data['config']['robot']['foot_radius']
    for row in rows:
        clearances = []
        for foot in row['actual_feet']:
            grade = gradient(data, float(foot[0]))
            clearances.append(foot[2]-height(data, float(foot[0]))-radius*np.sqrt(1+grade*grade))
        foot_clearances.append(clearances)
    swing = 1-np.array([r['planned_contacts'] for r in rows])
    maxima = np.max(np.where(swing, foot_clearances, -np.inf), axis=0)
    return dict(samples=len(rows), seconds=rows[-1]['time']-rows[0]['time'],
        distance=float(positions[-1, 0]-positions[0, 0]),
        maximum_tilt=max(r['tilt'] for r in rows), maximum_roll=max(abs(r['angles'][0]) for r in rows),
        maximum_pitch_error=max(abs(r['angles'][1]-r['pitch_reference']) for r in rows),
        maximum_height_error=max(abs(r['position'][2]-r['height_reference']) for r in rows),
        minimum_clearance=float(np.min(positions[:, 2]-surface)),
        lateral_error=float(np.max(np.abs(positions[:, 1]-positions[0, 1]))),
        speed_rmse=float(np.sqrt(np.mean([(r['velocity'][0]-velocity)**2 for r in rows]))),
        # 保留瞬时命令误差，另外核对实际速度对连续过滤参考的跟踪。
        tracking_speed_rmse=float(np.sqrt(np.mean([(r['velocity'][0]-r['filtered_velocity'])**2 for r in rows]))),
        swing_clearance=maxima.tolist(), slip=stance_slip(rows, cfg))
