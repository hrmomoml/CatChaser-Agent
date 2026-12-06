"""Verify package files using only Python's standard library."""
import argparse
import hashlib
import json
from pathlib import Path, PurePosixPath


def verify(root):
    root = Path(root).resolve()
    hashes = json.loads((root / 'SHA256SUMS.json').read_text(encoding='utf-8'))
    if not hashes:
        raise ValueError('Empty checksum manifest')
    for name, expected in hashes.items():
        relative = PurePosixPath(name)
        if relative.is_absolute() or '..' in relative.parts or '\\' in name or ':' in name:
            raise ValueError(f'Unsafe manifest path: {name}')
        path = (root / name).resolve()
        if not path.is_relative_to(root):
            raise ValueError(f'Unsafe resolved path: {name}')
        if hashlib.sha256(path.read_bytes()).hexdigest() != expected:
            raise ValueError(f'Hash mismatch: {name}')
    return len(hashes)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--package', type=Path, default=Path(__file__).resolve().parents[2])
    args = parser.parse_args()
    print(f'PASS: {verify(args.package)} package files')
