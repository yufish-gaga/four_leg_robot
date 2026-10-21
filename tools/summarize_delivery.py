"""从完整分母与原始 CSV 生成阶段十统计，失败不记为成功或零误差。"""
import argparse
import csv
import gzip
import json
import math
from pathlib import Path
from typing import Any, Iterator

import numpy as np
import yaml

from delivery_support import hashes, write_json


def telemetry(run: Path) -> Iterator[dict[str, str]]:
    path = run/'telemetry.csv'
    stream = path.open() if path.exists() else gzip.open(path.with_suffix('.csv.gz'), 'rt')
    with stream:
        yield from csv.DictReader(stream)


def sample_metrics(run: Path) -> dict[str, Any]:
    # 速度误差相对控制器过滤后的纵向参考，含启停；姿态仅统计行走任务窗口。
    samples = []
    for row in telemetry(run):
        if row['phase'] in ('startup', 'initial_stand'):
            continue
        velocity = json.loads(row['velocity'])[0]
        angles = json.loads(row['angles'])
        samples.append([float(row['time']), velocity-float(row['filtered_velocity']),
            angles[0], angles[1], float(row['tilt']), angles[1]-float(row.get('pitch_reference', 0)),
            float(row['age'])])
    if len(samples) < 2:
        raise ValueError('有效任务样本不足')
    values = np.asarray(samples)
    return dict(samples=len(values), recorded_seconds=float(values[-1, 0]-values[0, 0]),
        speed_reference_rmse=float(np.sqrt(np.mean(values[:, 1]**2))),
        maximum_tilt=float(np.max(values[:, 4])), roll_std=float(np.std(values[:, 2])),
        pitch_std=float(np.std(values[:, 3])), pitch_tracking_rmse=float(np.sqrt(np.mean(values[:, 5]**2))),
        maximum_feedback_age=float(np.max(values[:, 6])), maximum_sample_gap=float(np.max(np.diff(values[:, 0]))))


def interval(success: int, count: int) -> list[float]:
    # Wilson 95% 区间用于显示小样本不确定性，不把样本成功率当作总体保证。
    if not count:
        return [0., 1.]
    z = 1.959963984540054
    p = success/count
    divisor = 1+z*z/count
    center = (p+z*z/(2*count))/divisor
    radius = z*math.sqrt(p*(1-p)/count+z*z/(4*count*count))/divisor
    return [max(0., center-radius), min(1., center+radius)]


def distribution(values: list[float]) -> dict[str, float] | None:
    if not values:
        return None
    return dict(mean=float(np.mean(values)), minimum=min(values), maximum=max(values),
                p95=float(np.percentile(values, 95)), std=float(np.std(values)))


def case_summary(root: Path, group: str, name: str, expected: int) -> dict[str, Any]:
    rows, missing = [], []
    for trial in range(1, expected+1):
        run = root/group/name/f'{trial:02d}'
        if not (run/'execution.json').exists():
            missing.append(trial)
            continue
        row = json.loads((run/'execution.json').read_text())
        # 进程异常已判为失败的试验不再要求成功样本审计，但仍留在完整分母内。
        row['execution_passed'] = row['passed']
        if (run/'csv_audit.json').exists():
            row['independent_audit'] = json.loads((run/'csv_audit.json').read_text())
            row['passed'] = row['passed'] and row['independent_audit']['passed']
        result = json.loads((run/'results.json').read_text()) if (run/'results.json').exists() else {}
        row['path'] = str(run.relative_to(root))
        row['task'] = result.get('task')
        try:
            row['metrics'] = sample_metrics(run)
            task = result.get('task', {})
            row['metrics']['completion_seconds'] = (task['end_time']-task['start_time']
                if task.get('end_time') is not None and task.get('start_time') is not None else row['metrics']['recorded_seconds'])
        except (FileNotFoundError, ValueError, KeyError) as exc:
            row['metrics_error'] = str(exc)
            row['passed'] = False
        rows.append(row)
    successful = [r for r in rows if r['passed']]
    names = ('completion_seconds', 'recorded_seconds', 'speed_reference_rmse', 'maximum_tilt', 'roll_std', 'pitch_std',
             'pitch_tracking_rmse', 'maximum_feedback_age', 'maximum_sample_gap')
    statistics = {key: distribution([r['metrics'][key] for r in successful]) for key in names}
    statistics['wall_seconds'] = distribution([r['wall_seconds'] for r in successful])
    return dict(expected=expected, completed=len(rows), missing=missing, successes=len(successful),
        success_rate=len(successful)/expected, wilson_95=interval(len(successful), expected),
        statistics_successes_only=statistics, failures=[r for r in rows if not r['passed']], runs=rows)


def summarize(root: Path) -> dict[str, Any]:
    config = yaml.safe_load((root/'matrix.yaml').read_text())
    fixed = {name: case_summary(root, 'fixed', name, config['repetitions']) for name in config['fixed']}
    sweeps = {name: case_summary(root, 'sweeps', name, config['sweep_repetitions']) for name in config['sweeps']}
    frozen = root/'frozen'
    integrity = dict(source=hashes(frozen/'src') == json.loads((frozen/'source_sha256.json').read_text()),
        runtime=hashes(frozen/'install') == json.loads((frozen/'runtime_sha256.json').read_text()))
    cases = [*fixed.values(), *sweeps.values()]
    audit_complete = all('independent_audit' in r for c in cases for r in c['runs'] if r['execution_passed'])
    complete = audit_complete and all(not c['missing'] for c in cases)
    passed = complete and all(integrity.values()) and all(c['success_rate'] >= config['minimum_success_rate'] for c in fixed.values())
    return dict(passed=passed, complete=complete, audit_complete=audit_complete, empirical_target=config['minimum_success_rate'],
        fixed=fixed, sweeps=sweeps, integrity=integrity,
        scope=f'已知正向直线；最多{config["workers"]}个隔离仿真并发；失败计入分母；参数扫查不作20次成功率承诺')


def save_table(root: Path, summary: dict[str, Any]) -> None:
    rows = []
    for group in ('fixed', 'sweeps'):
        for name, value in summary[group].items():
            stats = value['statistics_successes_only']
            row = dict(group=group, case=name, successes=value['successes'], expected=value['expected'],
                completed=value['completed'], rate=value['success_rate'])
            for key in ('completion_seconds', 'speed_reference_rmse', 'maximum_tilt', 'roll_std', 'pitch_std'):
                item = stats[key]
                row[key+'_mean'] = item['mean'] if item else ''
                row[key+'_worst'] = item['maximum'] if item else ''
            rows.append(row)
    with (root/'statistics.csv').open('w') as stream:
        writer = csv.DictWriter(stream, fieldnames=list(rows[0]))
        writer.writeheader()
        writer.writerows(rows)


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('output', type=Path)
    args = parser.parse_args()
    result = summarize(args.output)
    write_json(args.output/'suite_summary.json', result)
    save_table(args.output, result)
    print(json.dumps({k: result[k] for k in ('passed', 'complete', 'integrity')}, ensure_ascii=False))


if __name__ == '__main__':
    main()
