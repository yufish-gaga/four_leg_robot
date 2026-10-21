"""比较两次真实仿真的爬阶速度波动；支持 CSV 与无损压缩记录。"""
import argparse
import json
from pathlib import Path
from typing import Any

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import numpy as np

from delivery_support import write_json
from summarize_delivery import telemetry


def samples(run: Path) -> list[dict[str, Any]]:
    # 限定同一台阶邻域，排除起立、手动停车和组合路线的坡面部分。
    data = json.loads((run/'manifest.json').read_text())
    steps = [s for s in data['segments'] if s['name'].startswith('step_')]
    lower, upper = steps[0]['x0']-.25, steps[-1]['x1']+.25
    rows = []
    for row in telemetry(run):
        if row['phase'] not in ('stairs_travel', 'combined_travel'):
            continue
        values = {k: json.loads(row[k]) for k in ('time', 'position', 'velocity', 'body_reference')}
        if lower <= values['position'][0] <= upper and row.get('planner', 'stairs') == 'stairs':
            rows.append(dict(values, stage=row['stairs_stage']))
    if len(rows) < 3:
        raise ValueError('台阶邻域样本不足，无法比较')
    return rows


def metrics(rows: list[dict[str, Any]]) -> dict[str, Any]:
    time = np.array([r['time'] for r in rows])
    position = np.array([r['position'] for r in rows])
    velocity = np.array([r['velocity'] for r in rows])[:, 0]
    reference = np.array([r['body_reference'] for r in rows])[:, :2]
    delta = np.diff(time)
    if np.any(delta <= 0):
        raise ValueError('遥测时间必须严格递增')
    # 先在统一 50 Hz 网格重采样再差分，避免 DDS 时间间隔抖动放大对比误差。
    grid = np.arange(time[0], time[-1], .02)
    if len(grid) < 3:
        raise ValueError('记录时长不足以估计参考加速度')
    ref = np.column_stack([np.interp(grid, time, reference[:, i]) for i in range(2)])
    accel = np.linalg.norm(np.diff(ref, n=2, axis=0)/.02**2, axis=1)
    weights = np.r_[delta, 0.]
    average = lambda mask: float(np.sum(weights*mask)/np.sum(weights))
    return dict(samples=len(rows), seconds=float(time[-1]-time[0]),
        x_range=[float(position[0, 0]), float(position[-1, 0])],
        mean_progress_speed=float((position[-1, 0]-position[0, 0])/(time[-1]-time[0])),
        longitudinal_speed_std=float(np.sqrt(average((velocity-average(velocity))**2))),
        near_zero_fraction=average(np.abs(velocity) < .003),
        reverse_fraction=average(velocity < -.003),
        reference_acceleration_p95=float(np.percentile(accel, 95)),
        reference_acceleration_p99=float(np.percentile(accel, 99)),
        stage_fractions={s: average(np.array([r['stage'] == s for r in rows]))
                         for s in ('transfer', 'swing', 'settle')})


def compare(baseline: Path, candidate: Path, output: Path) -> None:
    output.mkdir(parents=True, exist_ok=True)
    fig, axes = plt.subplots(3, 1, figsize=(11, 8), constrained_layout=True)
    result = {}
    for name, path in [('baseline', baseline), ('candidate', candidate)]:
        rows = samples(path)
        result[name] = metrics(rows)
        run_result = json.loads((path/'results.json').read_text())
        result[name].update(run=str(path.resolve()), passed=run_result['passed'],
                            failed_checks=[k for k, v in run_result.get('checks', {}).items() if not v])
        x = np.array([r['position'][0] for r in rows])
        t = np.array([r['time']-rows[0]['time'] for r in rows])
        axes[0].plot(t, x, label=name)
        axes[1].plot(t, [r['velocity'][0] for r in rows], label=name, alpha=.8)
        axes[2].plot(t, [r['body_reference'][1] for r in rows], label=name)
    for ax, label in zip(axes, ['Measured base x (m)', 'Measured velocity x (m/s)', 'Body reference y (m)']):
        ax.set_ylabel(label)
        ax.grid(alpha=.2)
        ax.legend()
    axes[-1].set_xlabel('Simulation time in stair neighborhood (s)')
    fig.savefig(output/'continuity.png', dpi=150)
    plt.close(fig)
    write_json(output/'continuity.json', result)


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('baseline', type=Path)
    parser.add_argument('candidate', type=Path)
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    compare(args.baseline, args.candidate, args.output)


if __name__ == '__main__':
    main()
