"""走完全程不等于侧摆合格；真实 CSV 质量检查应独立识别异常与缺数据。"""
import csv
import json
from pathlib import Path
import sys

sys.path.insert(0,str(Path(__file__).resolve().parent))
from audit_motion_quality import audit


def fixture(folder: Path, roll: float) -> None:
    (folder/'parameters').mkdir()
    (folder/'parameters/motion_quality.yaml').write_text('combined:\n  enabled: true\n  maximum_roll_degrees: 2.0\n  maximum_lateral_tracking_error: 0.012\n')
    (folder/'results.json').write_text(json.dumps(dict(passed=True,manifest=dict(scene='combined'))))
    with (folder/'telemetry.csv').open('w') as stream:
        w=csv.DictWriter(stream,fieldnames=['phase','route_stage','angles','position','body_reference']);w.writeheader()
        for _ in range(2):w.writerow(dict(phase='combined_travel',route_stage='stairs',angles=json.dumps([roll,0.]),position='[0,0,0]',body_reference='[0,0,0]'))


def test_completed_route_with_large_roll_is_rejected(tmp_path: Path) -> None:
    fixture(tmp_path,.1)
    result=audit(tmp_path)
    assert not result['passed'] and not result['checks']['roll']
    assert json.loads((tmp_path/'results.json').read_text())['passed']


def test_small_roll_passes_but_missing_telemetry_never_passes(tmp_path: Path) -> None:
    fixture(tmp_path,.01)
    assert audit(tmp_path)['passed']
    (tmp_path/'telemetry.csv').unlink()
    assert not audit(tmp_path)['passed']
