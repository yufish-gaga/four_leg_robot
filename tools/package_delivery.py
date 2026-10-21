"""打包源码和原始证据，提供 SHA-256；压缩包可在新目录合并解开复现。"""
import argparse
import hashlib
from pathlib import Path
import tarfile
from typing import Any

from delivery_support import write_json


def include(member: tarfile.TarInfo) -> tarfile.TarInfo | None:
    # 不带入缓存、测试临时文件或可重新构建的安装目录。
    if any(p in ('__pycache__', '.pytest_cache', '.git') for p in Path(member.name).parts):
        return None
    if member.name.endswith(('.pyc', '.download')):
        return None
    return member


def archive(root: Path, target: Path, files: list[Path]) -> dict[str, Any]:
    if target.exists():
        raise FileExistsError(f'交付包已存在：{target}')
    with tarfile.open(target, 'w:gz', dereference=True) as stream:
        for path in files:
            stream.add(path, arcname='go1_stage10/'+str(path.relative_to(root)), filter=include)
    with tarfile.open(target) as stream:
        # 检查每个成员都位于交付根下，禁止绝对路径与父目录逃逸。
        members = stream.getmembers()
        assert all(not Path(m.name).is_absolute() and '..' not in Path(m.name).parts for m in members)
        assert all(m.name.startswith('go1_stage10/') for m in members)
    digest = hashlib.sha256()
    with target.open('rb') as source:
        for block in iter(lambda: source.read(1024*1024), b''):
            digest.update(block)
    return dict(file=target.name, bytes=target.stat().st_size, members=len(members), sha256=digest.hexdigest())


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output', type=Path, default=Path('delivery'))
    args = parser.parse_args()
    root = Path.cwd()
    target = args.output.resolve()
    target.mkdir(parents=True, exist_ok=True)
    (target/'COLCON_IGNORE').touch()
    source = [root/p for p in ('src', 'tools', 'README.md', 'AGENT.md', 'plan.md', '.gitignore')]
    source.extend(p for p in (root/'docs').iterdir() if p.is_file())
    evidence = [p for p in (root/'docs').iterdir() if p.is_dir()]
    records = [archive(root, target/'go1_stage10_source.tar.gz', source),
               archive(root, target/'go1_stage10_evidence.tar.gz', evidence)]
    write_json(target/'manifest.json', dict(archives=records,
        extraction='两个压缩包解开到同一目录，工作空间为 go1_stage10；依赖版本见 docs/logs/stage10/acceptance/frozen'))
    (target/'SHA256SUMS').write_text(''.join(f'{r["sha256"]}  {r["file"]}\n' for r in records))


if __name__ == '__main__':
    main()
