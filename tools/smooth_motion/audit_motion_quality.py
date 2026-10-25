"""从真实遥测独立核对组合爬行侧摆；不改写原运动 results.json。"""
import csv
import gzip
import json
import math
from pathlib import Path
from typing import Any

import yaml


def quality(run: Path, rules: Path | None = None) -> dict[str, Any]:
    result=json.loads((run/'results.json').read_text())
    if result.get('manifest',{}).get('scene')!='combined':
        return dict(configured=False,applicable=False,passed=True)
    if rules is None:
        options=[run/'parameters/motion_quality.yaml',run/'overlay/share/go1_gazebo/config/motion_quality.yaml']
        rules=next((p for p in options if p.exists()),None)
    if rules is None:
        return dict(configured=False,applicable=True,passed=True,reason='历史记录未配置独立侧摆审计')
    cfg=yaml.safe_load(rules.read_text())['combined']
    if not isinstance(cfg['enabled'],bool):raise ValueError('侧摆审计开关必须为布尔值')
    if not cfg['enabled']:return dict(configured=True,enabled=False,applicable=True,passed=True)
    for key in ('maximum_roll_degrees','maximum_lateral_tracking_error'):
        value=cfg[key]
        if isinstance(value,bool) or not isinstance(value,(int,float)) or not math.isfinite(value) or value<=0:
            raise ValueError('侧摆审计门限必须为正有限数值')
    path=run/'telemetry.csv';maximum_roll=maximum_error=0.;samples=0
    with (path.open() if path.exists() else gzip.open(path.with_suffix('.csv.gz'),'rt')) as stream:
        for row in csv.DictReader(stream):
            if row['phase']!='combined_travel' or row['route_stage'] not in ('crawl','stairs'):continue
            roll=abs(float(json.loads(row['angles'])[0]))
            error=abs(float(json.loads(row['position'])[1])-float(json.loads(row['body_reference'])[1]))
            if not math.isfinite(roll) or not math.isfinite(error):raise ValueError('侧摆遥测含非有限数值')
            maximum_roll=max(maximum_roll,math.degrees(roll));maximum_error=max(maximum_error,error);samples+=1
    checks=dict(recorded_crawl=samples>=2,roll=maximum_roll<=cfg['maximum_roll_degrees'],
                lateral_tracking=maximum_error<=cfg['maximum_lateral_tracking_error'])
    return dict(configured=True,enabled=True,applicable=True,passed=all(checks.values()),checks=checks,
        limits=cfg,measurements=dict(maximum_roll_degrees=maximum_roll,
        maximum_lateral_tracking_error=maximum_error,samples=samples),rules_file=str(rules))


def audit(run: Path, rules: Path | None = None) -> dict[str, Any]:
    # 无遥测或配置错误必须明确失败；兼容历史记录时也明确记录未启用质量检查。
    try:
        result=quality(run,rules)
    except (ValueError,TypeError,KeyError,OSError) as exc:
        result=dict(configured=True,passed=False,error=str(exc))
    (run/'motion_quality.json').write_text(json.dumps(result,ensure_ascii=False,indent=2)+'\n')
    return result
