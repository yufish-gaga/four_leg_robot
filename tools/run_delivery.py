"""阶段十批量真实仿真；失败保留、可续跑、禁止覆盖与悄悄重试。"""
import argparse
from concurrent.futures import ThreadPoolExecutor, as_completed
import gzip
import json
from pathlib import Path
import shutil
import subprocess
import time
from typing import Any

import yaml

from delivery_support import children, freeze, hashes, living, prepare, stop, write_json


def execute(root: Path, group: str, name: str, trial: int, case: dict[str, Any],
            config: dict[str, Any], domain: int) -> dict[str, Any]:
    run = root/group/name/f'{trial:02d}'
    if (run/'execution.json').exists():
        return json.loads((run/'execution.json').read_text())
    # 中断留下的目录不能当作新试验覆盖，必须人工审计后续接。
    run.mkdir(parents=True, exist_ok=False)
    env = prepare(root, run, case)
    env.update(ROS_DOMAIN_ID=str(domain), IGN_PARTITION=f'go1_delivery_{root.name}_{group}_{name}_{trial}')
    simulation = yaml.safe_load((run/'overlay/share/go1_gazebo/config/simulation.yaml').read_text())
    if simulation.get('simulator') == 'classic':
        # Classic 另需独占 master 端口，ROS 域隔离不能隔离 Gazebo 世界。
        c = simulation['classic']
        env['GAZEBO_MASTER_URI'] = f'http://{c["master_host"]}:{c["master_port"]+domain}'
    kind = case['kind']
    launch = 'locomotion_check' if kind == 'flat' else kind+'_check'
    command = ['ros2', 'launch', 'go1_gazebo', launch+'.launch.py', f'output_dir:={run}']
    if kind != 'flat':
        command.append(f'config:={run/"input_terrain.yaml"}')
    write_json(run/'request.json', dict(group=group, case=name, trial=trial, specification=case,
        command=command, domain=domain, partition=env['IGN_PARTITION']))
    tracked: dict[int, float] = {}
    started = time.monotonic()
    with (run/'launch.log').open('w') as log:
        process = subprocess.Popen(command, env=env, stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
        while process.poll() is None and time.monotonic()-started < config['wall_timeout']:
            children(process, tracked)
            time.sleep(config['poll_seconds'])
        timed_out = process.poll() is None
        forced = stop(process, tracked, config['shutdown_seconds'])
        process.wait(timeout=config['shutdown_seconds'])
    elapsed = time.monotonic()-started
    result_path = run/'results.json'
    result = json.loads(result_path.read_text()) if result_path.exists() else {'passed': False, 'error': 'missing_results'}
    remaining = [p.pid for p in living(tracked)]
    audit = dict(group=group, case=name, trial=trial, result_passed=result.get('passed') is True,
        returncode=process.returncode, timed_out=timed_out, forced_pids=forced, remaining_pids=remaining,
        tracked_pids=tracked, wall_seconds=elapsed, error=result.get('error'),
        failed_checks=[k for k, v in result.get('checks', {}).items() if not v],
        passed=result.get('passed') is True and process.returncode == 0 and not timed_out and not forced and not remaining)
    # 保留第一轮可直接打开的 CSV，其余采用无损 gzip，原始样本不丢弃。
    csv = run/'telemetry.csv'
    if trial != 1 and csv.exists():
        with csv.open('rb') as source, gzip.open(csv.with_suffix('.csv.gz'), 'wb') as target:
            shutil.copyfileobj(source, target)
        csv.unlink()
    write_json(run/'execution.json', audit)
    return audit


def run_case(root: Path, group: str, name: str, case: dict[str, Any], count: int,
             config: dict[str, Any], domain: int) -> list[dict[str, Any]]:
    results = []
    for trial in range(1, count+1):
        # 可选为每次试验分配独立 DDS 域和 Classic master，避免紧接重启时发现信息串扰。
        trial_domain = domain+(trial-1)*config.get('trial_domain_stride', 0)
        result = execute(root, group, name, trial, case, config, trial_domain)
        results.append(result)
        print(f'{group}/{name}/{trial:02d}: {result["passed"]} ({result["wall_seconds"]:.1f}s) '
              f'{result["error"] or result["failed_checks"]}', flush=True)
    return results


def arguments() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output', type=Path, required=True)
    parser.add_argument('--config', type=Path, default=Path('src/go1_gazebo/config/delivery.yaml'))
    parser.add_argument('--group', choices=['fixed', 'sweeps'], default='fixed')
    parser.add_argument('--cases', nargs='+')
    parser.add_argument('--count', type=int)
    parser.add_argument('--workers', type=int)
    return parser.parse_args()


def validate_domains(config: dict[str, Any], group: str, count: int, workers: int) -> int:
    # 在启动任何节点前校验 Fast DDS 默认端口范围与隔离步长。
    case_stride, trial_stride = config.get('case_domain_stride', 0), config.get('trial_domain_stride', 0)
    if any(not isinstance(v, int) or isinstance(v, bool) or v < 0 for v in (case_stride, trial_stride)):
        raise ValueError('通信域步长须为非负整数')
    maximum = config['base_domain']+workers-1+(len(config[group])-1)*case_stride+(count-1)*trial_stride
    if not 0 <= config['base_domain'] <= maximum <= 232:
        raise ValueError('通信域分配超出 Fast DDS 默认端口范围 0..232')
    return case_stride


def run_batches(root: Path, config: dict[str, Any], group: str, names: list[str],
                count: int, workers: int, case_stride: int) -> list[dict[str, Any]]:
    # 每个工作线程及可选的每次试验独占通信域，Classic master 同步派生。
    batches = [names[i::workers] for i in range(workers)]
    def batch(index: int) -> list[dict[str, Any]]:
        result = []
        for name in batches[index]:
            domain = config['base_domain']+index+list(config[group]).index(name)*case_stride
            result.extend(run_case(root, group, name, config[group][name], count, config, domain))
        return result
    results = []
    with ThreadPoolExecutor(max_workers=workers) as pool:
        for future in as_completed([pool.submit(batch, i) for i in range(workers)]):
            results.extend(future.result())
    return results


def main() -> None:
    args = arguments()
    config = yaml.safe_load(args.config.read_text())
    root = args.output.resolve()
    root.mkdir(parents=True, exist_ok=True)
    (root/'COLCON_IGNORE').touch()
    if not (root/'frozen').exists():
        freeze(Path.cwd(), root)
        shutil.copyfile(args.config, root/'matrix.yaml')
    if config != yaml.safe_load((root/'matrix.yaml').read_text()):
        raise ValueError('验收矩阵已经冻结；修改矩阵请使用新输出根目录')
    expected = json.loads((root/'frozen/source_sha256.json').read_text())
    if hashes(Path('src')) != expected:
        raise ValueError('源码已变化，请为新版本使用新输出根目录')
    runtime = json.loads((root/'frozen/runtime_sha256.json').read_text())
    if hashes(root/'frozen/install') != runtime:
        raise ValueError('冻结执行资源发生变化')
    names = args.cases or list(config[args.group])
    count = args.count if args.count is not None else config['repetitions' if args.group == 'fixed' else 'sweep_repetitions']
    workers = args.workers if args.workers is not None else config['workers']
    if count < 1 or not 1 <= workers <= config['workers'] or not set(names) <= set(config[args.group]):
        raise ValueError('试验数须为正，场景须在冻结矩阵内，并发不能超过矩阵约定')
    stride = validate_domains(config, args.group, count, workers)
    results = run_batches(root, config, args.group, names, count, workers, stride)
    write_json(root/f'{args.group}_execution.json', results)
    if not all(r['passed'] for r in results):
        raise SystemExit(1)


if __name__ == '__main__':
    main()
