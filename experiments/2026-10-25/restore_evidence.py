"""按散列验证并恢复去重后的历史记录；拒绝越界路径和覆盖已有目录。"""
import argparse
import hashlib
import json
from pathlib import Path
import tarfile
from typing import Any


def verify(archive: Path, output: Path | None) -> dict[str, Any]:
    # 仅从已核对的对象读取字节，禁止直接 extractall 执行归档内的路径。
    if output is not None:
        output.mkdir(parents=True, exist_ok=False)
    with tarfile.open(archive, 'r|gz') as stream:
        # 顺序读取一次 gzip，避免按路径随机查找导致重复解压整个归档。
        verified: dict[str, bytes] = {}
        paths = None
        for item in stream:
            if not item.isfile():
                raise ValueError('归档含非常规文件')
            source = stream.extractfile(item)
            if source is None:
                raise ValueError('归档成员不可读取')
            data = source.read()
            if item.name == 'paths.json':
                paths = json.loads(data)
            elif item.name.startswith('objects/'):
                sha = item.name.removeprefix('objects/')
                if hashlib.sha256(data).hexdigest() != sha:
                    raise ValueError('归档对象校验失败')
                verified[sha] = data
            else:
                raise ValueError('归档含未知成员')
        if paths is None:
            raise ValueError('归档缺少 paths.json')
        for name, record in paths.items():
            relative = Path(name)
            if relative.is_absolute() or '..' in relative.parts:
                raise ValueError('归档含越界路径')
            sha = record['sha256']
            if sha not in verified:
                raise ValueError('缺少归档对象')
            data = verified[sha]
            if len(data) != record['bytes']:
                raise ValueError('归档大小校验失败')
            if output is not None:
                target = output / relative
                target.parent.mkdir(parents=True, exist_ok=True)
                target.write_bytes(data)
    return dict(verified=True, files=len(paths), unique_contents=len(verified), restored=output is not None)


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output', type=Path)
    args = parser.parse_args()
    archive = Path(__file__).resolve().with_name('iteration-evidence.tar.gz')
    print(json.dumps(verify(archive, args.output), ensure_ascii=False))


if __name__ == '__main__':
    main()
