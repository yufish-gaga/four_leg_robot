"""分别记录运动检查和进程退出状态，避免把 GUI 崩溃当作完整成功。"""
import json
from pathlib import Path
import sys
from typing import Any

from audit_motion_quality import audit


def check(run: Path, launch_status: int) -> dict[str, Any]:
    path = run/'results.json'
    result = json.loads(path.read_text()) if path.exists() else {}
    log = (run/'launch.log').read_text()
    failures = [line for line in log.splitlines() if 'process has died' in line]
    status = dict(motion_passed=result.get('passed') is True,
                  processes_clean=launch_status == 0 and not failures,
                  launch_returncode=launch_status, failed_processes=failures,
                  result_file=str(path))
    # 能完成路线也可能明显晃动；额外质量门限来自本次保存的参数，不读运行后的当前配置。
    status['motion_quality'] = audit(run)
    status['passed'] = status['motion_passed'] and status['processes_clean'] and status['motion_quality']['passed']
    (run/'run_status.json').write_text(json.dumps(status, ensure_ascii=False, indent=2)+'\n')
    print(f'运动检查：{"通过" if status["motion_passed"] else "未通过"}；'
          f'进程退出：{"正常" if status["processes_clean"] else "异常，请查看 launch.log"}')
    if status['motion_quality'].get('enabled'):
        print(f'侧摆质量：{"通过" if status["motion_quality"]["passed"] else "未通过，请查看 motion_quality.json"}')
    elif not status['motion_quality']['passed']:
        print('侧摆质量：无法完成审计，请查看 motion_quality.json')
    return status


if __name__ == '__main__':
    data = check(Path(sys.argv[1]), int(sys.argv[2]))
    raise SystemExit(0 if data['passed'] else 1)
