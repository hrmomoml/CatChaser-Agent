"""Build a verified local-only training archive; no environment or checkpoint bundles."""
import argparse
import hashlib
import json
from pathlib import Path
import shutil
import zipfile

from .crouch_validation import validate_dataset
from .crouch_training.verify_package import verify


def build(dataset, train, archive, staging):
    dataset, train, archive, staging = (Path(p).resolve() for p in (dataset, train, archive, staging))
    if archive.exists() or staging.exists():
        raise FileExistsError('Archive/staging already exists; use new paths')
    validation = validate_dataset(dataset, train)
    source = Path(__file__).parent
    root = staging / 'crouch_dataset_5080'
    (root / 'data').mkdir(parents=True)
    manifest = json.loads((dataset / 'manifest.json').read_text(encoding='utf-8'))
    for clip in manifest['clips']:
        for suffix in ('.npz', '.csv'):
            path = (dataset / clip['file']).with_suffix(suffix)
            shutil.copyfile(path, root / 'data' / path.name)
    shutil.copyfile(dataset / 'manifest.json', root / 'data/manifest.json')
    (root / 'data/validation_report.json').write_text(json.dumps(validation, indent=2), encoding='utf-8')
    (root / 'catplay_bridge/crouch_training').mkdir(parents=True)
    for filename in ('prepare_crouch.py', 'crouch_validation.py'):
        shutil.copyfile(source / filename, root / 'catplay_bridge' / filename)
    for filename in ('configure_training.py', 'verify_package.py'):
        shutil.copyfile(source / 'crouch_training' / filename, root / 'catplay_bridge/crouch_training' / filename)
    for filename in ('README_5080_CN.md', 'training_config.json'):
        shutil.copyfile(source / 'crouch_training' / filename, root / filename)
    shutil.copyfile(source.parent / 'LICENSE', root / 'LICENSE')
    (root / 'requirements-validation.txt').write_text('numpy==2.4.6\nscipy==1.17.1\nmujoco==4.1.0\n', encoding='utf-8')
    hashes = {path.relative_to(root).as_posix(): hashlib.sha256(path.read_bytes()).hexdigest()
              for path in sorted(root.rglob('*')) if path.is_file()}
    (root / 'SHA256SUMS.json').write_text(json.dumps(hashes, indent=2), encoding='utf-8')
    verify(root)
    with zipfile.ZipFile(archive, 'x', compression=zipfile.ZIP_DEFLATED) as stream:
        for path in sorted(root.rglob('*')):
            if path.is_file():
                stream.write(path, path.relative_to(staging).as_posix())
    with zipfile.ZipFile(archive) as stream:
        if stream.testzip() is not None:
            raise ValueError('ZIP CRC validation failed')
        expected = {'crouch_dataset_5080/' + name for name in hashes} | {'crouch_dataset_5080/SHA256SUMS.json'}
        if len(stream.namelist()) != len(expected) or set(stream.namelist()) != expected:
            raise ValueError('ZIP member mismatch')
        for name, digest in hashes.items():
            if hashlib.sha256(stream.read('crouch_dataset_5080/' + name)).hexdigest() != digest:
                raise ValueError(f'ZIP payload mismatch: {name}')
    report = {'archive': str(archive), 'bytes': archive.stat().st_size,
              'sha256': hashlib.sha256(archive.read_bytes()).hexdigest(),
              'payload_files': len(hashes), 'clips': len(validation['clips']),
              'frames': sum(c['frames'] for c in validation['clips']),
              'minimum_com_margin_m': min(c['minimum_com_margin_m'] for c in validation['clips']),
              'maximum_joint_speed_rad_s': max(c['max_joint_speed_rad_s'] for c in validation['clips']),
              'training_executed': False, 'dynamic_rollout_executed': False}
    print(json.dumps(report, indent=2))
    return report


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    for name in ('dataset', 'train-repo', 'archive', 'staging', 'report'):
        parser.add_argument('--' + name, required=True, type=Path)
    args = parser.parse_args()
    if args.report.exists():
        raise FileExistsError(args.report)
    result = build(args.dataset, args.train_repo, args.archive, args.staging)
    with args.report.open('x', encoding='utf-8') as stream:
        json.dump(result, stream, indent=2)
