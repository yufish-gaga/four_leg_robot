"""独立核对正式原始 CSV、冻结参数、SDF 和结束支撑，结果不覆盖原始判定。"""
import argparse
import hashlib
import json
from pathlib import Path
import re
from typing import Any

import numpy as np
import yaml

from go1_gazebo.terrain import generate
from delivery_support import write_json
from summarize_delivery import telemetry


def audit_csv(run: Path, result: dict[str, Any], cfg: dict[str, Any]) -> dict[str, Any]:
    maximum_rate = maximum_alignment = 0.
    diagonal = total_trot = 0
    previous = None
    holds = []
    hold_start = result.get('task', {}).get('goal_hold_start')
    for row in telemetry(run):
        now = float(row['time'])
        target = np.asarray(json.loads(row['target']))
        contacts = json.loads(row['contacts'])
        if previous is not None:
            dt = now-float(previous['time'])
            if dt <= 0:
                raise ValueError('遥测时间非严格递增')
            maximum_rate = max(maximum_rate, float(np.max(np.abs(target-json.loads(previous['target'])))/dt))
            # 入阶和出阶共用校准限速，两个交接平台都要从原始足端参考独立核对。
            if row.get('route_stage') == previous.get('route_stage') and row.get('route_stage') in ('transfer_brake', 'exit_brake'):
                if 0 < float(previous['alignment_distance']) < float(row['alignment_distance']):
                    change = np.asarray(json.loads(row['desired_feet']))[:, :2]-np.asarray(json.loads(previous['desired_feet']))[:, :2]
                    maximum_alignment = max(maximum_alignment, float(np.max(np.linalg.norm(change, axis=1)))/dt)
        if row['gait'] == 'trot' and float(row['filtered_velocity']) > cfg['combined.yaml']['route']['stairs_velocity']:
            total_trot += 1
            diagonal += contacts in ([1, 0, 0, 1], [0, 1, 1, 0])
        if hold_start is not None and now >= hold_start:
            holds.append((now, json.loads(row['position']), contacts,
                          float(np.linalg.norm(json.loads(row['velocity']))), float(row['tilt'])))
        previous = row
    checks = dict(joint_reference_rate=maximum_rate <= cfg['locomotion.yaml']['joint_target_speed']+1e-8)
    if holds:
        first = np.asarray(holds[0][1])[:2]
        rules = result['manifest']['config']['rules']
        checks['recorded_goal_hold'] = (holds[-1][0]-holds[0][0] >= rules['goal_hold']
            and all(sum(h[2]) == 4 and h[3] <= rules['maximum_stop_speed'] and h[4] <= rules['goal_maximum_tilt']
                    and np.linalg.norm(np.asarray(h[1])[:2]-first) <= rules['maximum_stop_drift'] for h in holds))
    if result.get('manifest', {}).get('scene') == 'combined':
        slope = result['measurements']['slope']
        checks.update(actual_diagonal_contacts=total_trot > 0 and diagonal/total_trot >= cfg['locomotion.yaml']['test']['minimum_diagonal_fraction'],
            slope_swing_clearance=min(slope['swing_clearance']) > cfg['slope.yaml']['test']['minimum_swing_clearance'],
            slope_slip_fraction=slope['slip']['slip_fraction'] <= cfg['slope.yaml']['test']['maximum_slip_fraction'],
            anchor_alignment_rate=maximum_alignment <= cfg['combined.yaml']['route']['anchor_alignment_rate']+1e-8)
    return dict(passed=all(checks.values()), checks={k: bool(v) for k, v in checks.items()},
        maximum_joint_reference_rate=maximum_rate, maximum_anchor_alignment_rate=maximum_alignment,
        actual_diagonal_contact_fraction=diagonal/total_trot if total_trot else None)


def audit_run(root: Path, run: Path) -> dict[str, Any]:
    request = json.loads((run/'request.json').read_text())
    result = json.loads((run/'results.json').read_text())
    share = run/'overlay/share/go1_gazebo'
    cfg = {p.name: yaml.safe_load(p.read_text()) for p in (share/'config').glob('*.yaml')}
    audit = audit_csv(run, result, cfg)
    # launch 可以在节点崩溃后返回 0，必须独立确认控制节点正常收尾与原生停止响应。
    log = (run/'launch.log').read_text()
    kind = request['specification']['kind']
    controller = 'locomotion' if kind == 'flat' else kind+'_locomotion'
    audit['checks']['controller_clean_exit'] = bool(re.search(r'\['+controller+r'-\d+\]: process has finished cleanly', log))
    classic = cfg['simulation.yaml'].get('simulator') == 'classic'
    audit['checks']['native_stop_acknowledged'] = (bool(re.search(r'\[gzserver-\d+\]: process has finished cleanly', log))
        if classic else bool(re.search(r'\[ign-\d+\] data: true', log)))
    crashes = [line for line in log.splitlines() if 'process has died' in line]
    audit['checks']['no_unexpected_crashes'] = all('[ign gazebo-' in line and 'exit code -2,' in line for line in crashes)
    frozen = root/'frozen/install/go1_gazebo'
    source = frozen/'lib/python3.10/site-packages/go1_gazebo'
    if 'manifest' in result:
        manifest = result['manifest']
        sdf, _ = generate(manifest['config'], manifest['scene'])
        audit['checks']['sdf_rebuilt'] = sdf == (run/'world.sdf').read_text()
        expected = {f'python/{p.name}': hashlib.sha256(p.read_bytes()).hexdigest() for p in source.glob('*.py')}
        expected.update({f'config/{p.name}': hashlib.sha256(p.read_bytes()).hexdigest() for p in (share/'config').glob('*.yaml')})
        audit['checks']['frozen_baseline'] = all(manifest['baseline_sha256'].get(k) == v for k, v in expected.items())
    audit['request'] = request['specification']
    audit['passed'] = all(audit['checks'].values())
    return audit


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('root', type=Path)
    args = parser.parse_args()
    results = {}
    for path in sorted(args.root.glob('*/*/*/execution.json')):
        run = path.parent
        execution = json.loads(path.read_text())
        if not execution['passed']:
            continue
        try:
            audit = audit_run(args.root, run)
        except (ValueError, KeyError, OSError) as exc:
            audit = dict(passed=False, error=str(exc))
        write_json(run/'csv_audit.json', audit)
        results[str(run.relative_to(args.root))] = audit['passed']
    write_json(args.root/'independent_audit.json', dict(passed=all(results.values()) and bool(results), runs=results))
    print(f'独立核对：{sum(results.values())}/{len(results)}')


if __name__ == '__main__':
    main()
