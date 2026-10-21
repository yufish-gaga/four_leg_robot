"""阶段十统计图与真实遥测驱动的三维演示；明确标注回放而非 GUI 录像。"""
import argparse
import json
from pathlib import Path
from typing import Any

import matplotlib
matplotlib.use('Agg')
from matplotlib import animation
import matplotlib.pyplot as plt
from mpl_toolkits.mplot3d.art3d import Poly3DCollection
import numpy as np

from go1_gazebo.kinematics import LegKinematics
from go1_gazebo.model import official_robot
from summarize_delivery import telemetry


def draw_statistics(root: Path, output: Path) -> None:
    summary = json.loads((root/'suite_summary.json').read_text())
    names = list(summary['fixed'])
    cases = [summary['fixed'][n] for n in names]
    fig, axes = plt.subplots(2, 2, figsize=(13, 8), constrained_layout=True)
    counts = np.array([c['successes'] for c in cases])
    axes[0, 0].bar(names, counts, color='#258c7b')
    axes[0, 0].axhline(18, color='#bf4e30', linestyle='--', label='18/20 empirical target')
    axes[0, 0].set_ylim(0, 22)
    axes[0, 0].set_ylabel('Successful independent starts / 20')
    axes[0, 0].legend()
    metrics = [('completion_seconds', 'Task completion duration (s)'),
               ('speed_reference_rmse', 'Longitudinal speed reference RMSE (m/s)'),
               ('maximum_tilt', 'Maximum tilt (rad)')]
    for ax, (key, label) in zip(axes.ravel()[1:], metrics):
        values = [[r['metrics'][key] for r in c['runs'] if r['passed']] for c in cases]
        ax.boxplot(values, labels=names, showmeans=True)
        ax.set_ylabel(label)
    for ax in axes.ravel():
        ax.tick_params(axis='x', rotation=30)
        ax.grid(axis='y', alpha=.2)
    fig.suptitle('Go1 stage 10 | fixed-condition independent simulation trials')
    fig.savefig(output/'stage10_statistics.png', dpi=150)
    plt.close(fig)


def load_rows(run: Path) -> list[dict[str, Any]]:
    # 只转换绘图需要的字段；所有帧来自原始测量，足端不沿期望轨迹重画。
    result = []
    for row in telemetry(run):
        if row.get('phase') != 'combined_travel':
            continue
        for key in ('position', 'velocity', 'q', 'actual_feet', 'contacts', 'com', 'angles', 'body_reference'):
            row[key] = np.asarray(json.loads(row[key]), dtype=float)
        for key in ('time', 'filtered_velocity', 'tilt', 'support_margin', 'pitch_reference'):
            row[key] = float(row[key])
        result.append(row)
    assert len(result) > 2, '组合演示缺少实际样本'
    return result


def draw_tracking(run: Path, output: Path) -> None:
    rows = load_rows(run)
    t = np.array([r['time']-rows[0]['time'] for r in rows])
    fig, axes = plt.subplots(4, 1, figsize=(12, 10), sharex=True, constrained_layout=True)
    axes[0].plot(t, [r['position'][2] for r in rows], label='Measured base z')
    axes[0].plot(t, [r['body_reference'][2] for r in rows], '--', label='Base reference z')
    for leg, name in enumerate(('FR', 'FL', 'RR', 'RL')):
        axes[0].plot(t, [r['actual_feet'][leg, 2] for r in rows], alpha=.7, label=name+' measured foot z')
    axes[0].set_ylabel('Height (m)')
    axes[1].plot(t, [r['angles'][1] for r in rows], label='Pitch')
    axes[1].plot(t, [r['pitch_reference'] for r in rows], '--', label='Pitch reference')
    axes[1].plot(t, [r['angles'][0] for r in rows], label='Roll')
    axes[1].set_ylabel('Angle (rad)')
    # 实际纵向速度与过滤后的控制参考同时绘制，显示启停和爬阶机身转移。
    axes[2].plot(t, [r['velocity'][0] for r in rows], label='Measured longitudinal velocity', alpha=.75)
    axes[2].plot(t, [r['filtered_velocity'] for r in rows], '--', label='Filtered speed reference')
    axes[2].set_ylabel('Speed (m/s)')
    axes[3].plot(t, [r['support_margin'] if r['planner'] == 'stairs' else np.nan for r in rows], label='Measured COM triangle margin')
    axes[3].axhline(0., color='black', linewidth=.7)
    axes[3].set_ylabel('COM margin (m)')
    axes[3].set_xlabel('Simulation task time (s)')
    for ax in axes:
        ax.grid(alpha=.2)
        ax.legend(loc='upper left', ncol=3, fontsize=8)
    fig.suptitle('Independent combined route | actual telemetry')
    fig.savefig(output/'stage10_tracking.png', dpi=150)
    plt.close(fig)


def leg_points(model: LegKinematics, q: np.ndarray) -> np.ndarray:
    a, b, _ = q
    ca, sa = np.cos(a), np.sin(a)
    rotation = np.array([[1, 0, 0], [0, ca, -sa], [0, sa, ca]])
    hip = model.origin
    thigh = hip+rotation@np.array([0., model.lateral, 0.])
    knee = thigh+rotation@np.array([-model.upper_length*np.sin(b), 0., -model.upper_length*np.cos(b)])
    return np.array([hip, thigh, knee, hip+model.forward(q)])


def measured_pose(row: dict[str, Any], models: list[LegKinematics]) -> tuple[np.ndarray, list[np.ndarray]]:
    # 用实际足端与实际关节正解恢复完整旋转，包括 CSV 中未单列的偏航。
    chains = [leg_points(m, q) for m, q in zip(models, row['q'].reshape(4, 3))]
    local = np.array([p[-1] for p in chains])
    world = row['actual_feet']-row['position']
    u, _, vt = np.linalg.svd((local-local.mean(axis=0)).T@(world-world.mean(axis=0)))
    rotate = vt.T@np.diag([1., 1., np.linalg.det(vt.T@u.T)])@u.T
    assert np.max(np.abs(local@rotate.T-world)) < 1e-6, '回放几何与原始实际足端不一致'
    return rotate, [p@rotate.T+row['position'] for p in chains]


def box_faces(points: np.ndarray) -> list[np.ndarray]:
    return [points[list(i)] for i in ((0, 1, 2, 3), (4, 5, 6, 7), (0, 1, 5, 4),
                                     (1, 2, 6, 5), (2, 3, 7, 6), (3, 0, 4, 7))]


def video_frame(ax: Any, row: dict[str, Any], models: list[LegKinematics], data: dict[str, Any],
                body: np.ndarray, body_offset: np.ndarray, start: float) -> None:
    ax.clear()
    x, _, z = row['position']
    for s in data['segments']:
        lo, hi = max(s['x0'], x-1.), min(s['x1'], x+1.2)
        if lo >= hi:
            continue
        y = data['config']['geometry']['width']/2
        grade = (s['z1']-s['z0'])/(s['x1']-s['x0'])
        z0, z1 = s['z0']+(lo-s['x0'])*grade, s['z0']+(hi-s['x0'])*grade
        p = np.array([[lo, -y, z0], [hi, -y, z1], [hi, y, z1], [lo, y, z0]])
        ax.add_collection3d(Poly3DCollection([p], facecolor='#d3dbe4', edgecolor='#9cabbc', alpha=.6, zorder=1))
    rotation, chains = measured_pose(row, models)
    points = (body+body_offset)@rotation.T+row['position']
    ax.add_collection3d(Poly3DCollection(box_faces(points), facecolor='#344d6a', edgecolor='#193449', zorder=3))
    for chain, color, contact in zip(chains, ('#e17b43', '#ddae39', '#399c8c', '#488cc3'), row['contacts']):
        ax.plot(*chain.T, color=color, linewidth=5, solid_capstyle='round', zorder=4)
        ax.scatter(*chain[-1], color='#1b7055' if contact else '#c64238', s=35, zorder=5)
    ax.scatter(*row['com'], color='#d14e75', s=40, zorder=5)
    ax.set(xlim=(x-1., x+1.2), ylim=(-.65, .65), zlim=(max(-.1, z-.65), z+.25),
           xlabel='World x (m)', ylabel='World y (m)', zlabel='World z (m)')
    ax.set_box_aspect((2.2, 1.3, .9))
    ax.view_init(elev=21, azim=-68)
    margin = f'{row["support_margin"]:.3f} m' if row['stairs_stage'] == 'swing' else 'n/a (four-support transfer)'
    ax.set_title(f'SIMULATION TELEMETRY REPLAY | 4x\nt={row["time"]-start:6.1f}s  '
                 f'{row["route_stage"]}  contacts={int(sum(row["contacts"]))}/4\n'
                 f'tilt={row["tilt"]:.3f} rad  swing COM margin={margin}', fontsize=10)


def render_video(run: Path, target: Path) -> None:
    rows = load_rows(run)
    data = json.loads((run/'manifest.json').read_text())
    robot = official_robot()
    models = [LegKinematics.from_urdf(robot, leg) for leg in ('FR', 'FL', 'RR', 'RL')]
    collision = robot.find("link[@name='trunk']/collision")
    sizes = np.fromstring(collision.find('geometry/box').get('size'), sep=' ')/2
    offset = np.fromstring(collision.find('origin').get('xyz'), sep=' ')
    body = np.array([[x, y, z] for z in (-sizes[2], sizes[2])
                     for x, y in ((-sizes[0], -sizes[1]), (sizes[0], -sizes[1]),
                                  (sizes[0], sizes[1]), (-sizes[0], sizes[1]))])
    times = np.array([r['time'] for r in rows])
    indices = np.unique(np.r_[np.searchsorted(times, np.arange(times[0], times[-1], 4/16)), len(times)-1])
    fig = plt.figure(figsize=(10, 6), dpi=100)
    ax = fig.add_subplot(111, projection='3d', computed_zorder=False)
    def frame(index: int) -> None:
        video_frame(ax, rows[index], models, data, body, offset, times[0])
    movie = animation.FuncAnimation(fig, frame, frames=indices, interval=1000/16)
    movie.save(target, writer=animation.FFMpegWriter(fps=16, codec='libx264',
        extra_args=['-pix_fmt', 'yuv420p', '-crf', '23', '-threads', '1']))
    plt.close(fig)


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('root', type=Path)
    parser.add_argument('--run', type=Path)
    parser.add_argument('--output', type=Path, default=Path('docs'))
    parser.add_argument('--video', action='store_true')
    args = parser.parse_args()
    if (args.root/'suite_summary.json').exists():
        draw_statistics(args.root, args.output)
    if args.run:
        draw_tracking(args.run, args.output)
        if args.video:
            # 遥测重绘使用独立名称，避免覆盖真实 Gazebo 窗口录像。
            render_video(args.run, args.output/'stage10_telemetry_replay.mp4')


if __name__ == '__main__':
    main()
