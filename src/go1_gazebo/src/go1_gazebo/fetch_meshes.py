"""按固定上游清单下载资源，大网格通过哈希校验后才替换本地文件。"""
import argparse
from concurrent.futures import ThreadPoolExecutor
import hashlib
import json
from pathlib import Path
import subprocess
from typing import Any


def valid(path: Path, entry: dict[str, Any]) -> bool:
    if not path.is_file() or path.stat().st_size != entry['size']:
        return False
    content = path.read_bytes()
    header = f'blob {len(content)}\0'.encode()
    return hashlib.sha1(header + content).hexdigest() == entry['git_blob_sha1']


def fetch(root: Path, entry: dict[str, Any]) -> None:
    relative = Path(entry['path'])
    if relative.is_absolute() or '..' in relative.parts:
        raise ValueError('上游清单包含非法相对路径')
    if not entry['url'].startswith('https://raw.githubusercontent.com/unitreerobotics/unitree_ros/'):
        raise ValueError('只接受指定官方仓库的 HTTPS 资源')
    target = root / relative
    if valid(target, entry):
        return
    target.parent.mkdir(parents=True, exist_ok=True)
    temporary = target.with_suffix(target.suffix + '.download')
    subprocess.run(['curl', '--fail', '--location', '--retry', '3',
                    '--connect-timeout', '15', '--max-time', '300',
                    '--silent', '--show-error', '--output', str(temporary),
                    entry['url']], check=True, timeout=1250)
    if not valid(temporary, entry):
        temporary.unlink(missing_ok=True)
        raise ValueError(f'官方资源哈希不匹配：{relative}')
    temporary.replace(target)


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--directory', required=True, type=Path)
    args = parser.parse_args()
    manifest = json.loads((args.directory / 'upstream_manifest.json').read_text())
    # 并行下载互不依赖的网格；任何一个失败都会令命令返回失败。
    with ThreadPoolExecutor(max_workers=4) as pool:
        list(pool.map(lambda entry: fetch(args.directory, entry), manifest['files']))


if __name__ == '__main__':
    main()
