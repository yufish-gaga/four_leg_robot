"""阶段十冻结、配置覆盖与进程审计；不改动控制器或验收门限。"""
import hashlib
import json
import os
from pathlib import Path
import shutil
import signal
import subprocess
from typing import Any

import psutil
import yaml


def write_json(path: Path, value: Any) -> None:
    # 原子更新进度，读取端不会看到半份 JSON。
    temporary = path.with_suffix('.tmp')
    temporary.write_text(json.dumps(value, indent=2, ensure_ascii=False, allow_nan=False)+'\n')
    temporary.replace(path)


def hashes(root: Path) -> dict[str, str]:
    return {str(p.relative_to(root)): hashlib.sha256(p.read_bytes()).hexdigest()
            for p in sorted(root.rglob('*')) if p.is_file()
            and '__pycache__' not in p.parts and '.pytest_cache' not in p.parts
            and p.suffix != '.pyc'}


def freeze(workspace: Path, output: Path) -> None:
    # 解引用 symlink-install，冻结实际执行的 Python、资源和原生动态库。
    target = output/'frozen'
    target.mkdir()
    shutil.copytree(workspace/'src', target/'src', ignore=shutil.ignore_patterns('__pycache__', '.pytest_cache', '*.pyc'))
    shutil.copytree(workspace/'install', target/'install', ignore=shutil.ignore_patterns('__pycache__', '*.pyc'))
    # ament_python 的 egg-link 含绝对开发路径，展开包和元数据后才能独立冻结。
    python = target/'install/go1_gazebo/lib/python3.10/site-packages'
    for link in python.glob('*.egg-link'):
        origin = Path(link.read_text().splitlines()[0])
        for source in origin.iterdir():
            if source.is_dir() and (source.name == 'go1_gazebo' or source.name.endswith('.egg-info')):
                shutil.copytree(source, python/source.name, ignore=shutil.ignore_patterns('__pycache__', '*.pyc'))
        link.unlink()
    write_json(target/'source_sha256.json', hashes(target/'src'))
    write_json(target/'runtime_sha256.json', hashes(target/'install'))
    (target/'dependencies.tsv').write_text(subprocess.check_output(
        ['dpkg-query', '-W', '-f=${Package}\t${Version}\n'], text=True))
    (target/'system.txt').write_text(subprocess.check_output(['uname', '-a'], text=True)
        + Path('/etc/os-release').read_text())
    write_json(target/'environment.json', {k: os.environ.get(k) for k in
        ('ROS_DISTRO', 'RMW_IMPLEMENTATION', 'PYTHONNOUSERSITE', 'PATH',
         'OPENBLAS_NUM_THREADS', 'OMP_NUM_THREADS')})


def merge(base: dict[str, Any], patch: dict[str, Any]) -> None:
    for key, value in patch.items():
        if key not in base:
            raise ValueError(f'未知覆盖参数：{key}')
        if isinstance(value, dict):
            merge(base[key], value)
        else:
            base[key] = value


def prepare(root: Path, run: Path, case: dict[str, Any]) -> dict[str, str]:
    # 标准 ament 前缀覆盖只替换本次配置；执行代码来自冻结安装，源码不被改写。
    frozen = root/'frozen/install'
    prefix = run/'overlay'
    share = prefix/'share/go1_gazebo'
    shutil.copytree(frozen/'go1_gazebo/share/go1_gazebo', share)
    index = prefix/'share/ament_index/resource_index/packages'
    index.mkdir(parents=True)
    (index/'go1_gazebo').touch()
    (prefix/'lib').symlink_to(frozen/'go1_gazebo/lib')
    for name, patch in case.get('tuning', {}).items():
        path = share/'config'/name
        cfg = yaml.safe_load(path.read_text())
        merge(cfg, patch)
        path.write_text(yaml.safe_dump(cfg, sort_keys=False))
    terrain_name = 'combined_terrain.yaml' if case['kind'] == 'combined' else 'terrain.yaml'
    cfg = yaml.safe_load((share/'config'/terrain_name).read_text())
    merge(cfg['geometry'], case.get('geometry', {}))
    if 'spawn' in case:
        cfg['robot']['spawn'] = case['spawn']
    (run/'input_terrain.yaml').write_text(yaml.safe_dump(cfg, sort_keys=False))
    env = dict(os.environ)
    prefixes = [str(prefix), *(str(frozen/p) for p in ('go1_gazebo', 'go1_description', 'go1_standing_controller'))]
    env['AMENT_PREFIX_PATH'] = ':'.join(prefixes)+':'+env.get('AMENT_PREFIX_PATH', '')
    python = frozen/'go1_gazebo/lib/python3.10/site-packages'
    env['PYTHONPATH'] = str(python)+':'+env.get('PYTHONPATH', '')
    env['LD_LIBRARY_PATH'] = str(frozen/'go1_standing_controller/lib')+':'+env.get('LD_LIBRARY_PATH', '')
    env['ROS_LOG_DIR'] = str(run/'ros_logs')
    env['ROS_LOCALHOST_ONLY'] = '1'
    env['RCUTILS_COLORIZED_OUTPUT'] = '0'
    return env


def children(process: subprocess.Popen, tracked: dict[int, float]) -> None:
    try:
        for item in [psutil.Process(process.pid), *psutil.Process(process.pid).children(recursive=True)]:
            tracked[item.pid] = item.create_time()
    except psutil.NoSuchProcess:
        return


def living(tracked: dict[int, float]) -> list[psutil.Process]:
    result = []
    for pid, created in tracked.items():
        try:
            item = psutil.Process(pid)
            if item.create_time() == created and item.status() != psutil.STATUS_ZOMBIE:
                result.append(item)
        except psutil.NoSuchProcess:
            continue
    return result


def stop(process: subprocess.Popen, tracked: dict[int, float], seconds: float) -> list[int]:
    # 仅操作本次记录的 PID 与创建时刻，避免 PID 重用后误杀别的仿真。
    children(process, tracked)
    survivors = living(tracked)
    forced = [p.pid for p in survivors]
    for item in survivors:
        try:
            item.send_signal(signal.SIGINT)
        except psutil.NoSuchProcess:
            continue
    _, survivors = psutil.wait_procs(survivors, timeout=seconds)
    for item in survivors:
        try:
            item.kill()
        except psutil.NoSuchProcess:
            continue
    psutil.wait_procs(survivors, timeout=seconds)
    return forced
