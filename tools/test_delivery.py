"""交付工具边界测试：覆盖只作用于单次配置，旧结果不可覆盖。"""
import os
import csv
import hashlib
import json
from pathlib import Path
import tarfile

import pytest
import yaml

from delivery_support import merge, prepare
from run_delivery import execute
from package_delivery import archive
from summarize_delivery import case_summary, interval


def test_overlay_keeps_original_and_thresholds(tmp_path: Path) -> None:
    # 速度试验不能改写原始配置或放宽姿态门限。
    frozen = tmp_path/'frozen/install/go1_gazebo'
    config = frozen/'share/go1_gazebo/config'
    config.mkdir(parents=True)
    (frozen/'lib').mkdir()
    original = dict(test=dict(velocity=0.06, maximum_tilt=0.35))
    (config/'slope.yaml').write_text(yaml.safe_dump(original))
    (config/'terrain.yaml').write_text(yaml.safe_dump(dict(geometry=dict(slope_angle_deg=5), robot=dict(spawn=[0, 0, .38]))))
    run = tmp_path/'trial'
    run.mkdir()
    env = prepare(tmp_path, run, dict(kind='slope', geometry=dict(slope_angle_deg=7.5),
        tuning={'slope.yaml': {'test': {'velocity': .04}}}))
    changed = yaml.safe_load((run/'overlay/share/go1_gazebo/config/slope.yaml').read_text())
    assert changed == dict(test=dict(velocity=.04, maximum_tilt=.35))
    assert yaml.safe_load((config/'slope.yaml').read_text()) == original
    assert env['AMENT_PREFIX_PATH'].split(':')[0] == str(run/'overlay')
    assert os.environ.get('AMENT_PREFIX_PATH') != env['AMENT_PREFIX_PATH']


def test_reject_unknown_parameter_and_partial_run(tmp_path: Path) -> None:
    with pytest.raises(ValueError, match='未知'):
        merge({'velocity': .06}, {'velocty': .04})
    (tmp_path/'fixed/slope/01').mkdir(parents=True)
    with pytest.raises(FileExistsError):
        execute(tmp_path, 'fixed', 'slope', 1, {'kind': 'slope'}, {}, 201)


def test_missing_and_failed_runs_stay_in_denominator(tmp_path: Path) -> None:
    # 只有一份成功、一份失败和一份缺失时必须是 1/3，不能把缺失默默丢掉。
    for index, passed in ((1, True), (2, False)):
        run = tmp_path/'fixed/flat'/f'{index:02d}'
        run.mkdir(parents=True)
        (run/'execution.json').write_text(json.dumps(dict(passed=passed, wall_seconds=2.)))
        row = dict(phase='trot', time='1', velocity='[0.1,0,0]', angles='[0,0]',
                   filtered_velocity='.1', tilt='0', age='0.005')
        with (run/'telemetry.csv').open('w') as stream:
            writer = csv.DictWriter(stream, fieldnames=list(row))
            writer.writeheader(); writer.writerow(row)
            writer.writerow(dict(row, time='2'))
    result = case_summary(tmp_path, 'fixed', 'flat', 3)
    assert result['success_rate'] == 1/3 and result['missing'] == [3]
    assert len(result['failures']) == 1
    assert interval(20, 20)[0] == pytest.approx(.83887484)


def test_archive_content_digest_and_overwrite_guard(tmp_path: Path) -> None:
    source = tmp_path/'src.txt'
    source.write_text('可复现的冻结源码\n')
    target = tmp_path/'source.tar.gz'
    record = archive(tmp_path, target, [source])
    assert record['sha256'] == hashlib.sha256(target.read_bytes()).hexdigest()
    with tarfile.open(target) as stream:
        assert stream.extractfile('go1_stage10/src.txt').read() == source.read_bytes()
    with pytest.raises(FileExistsError):
        archive(tmp_path, target, [source])
