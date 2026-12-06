"""Select one verified reference in the pinned upstream config; never starts training."""
import argparse
import ast
import hashlib
import json
from pathlib import Path
import subprocess

from .verify_package import verify

CONFIG_PATH = 'robolab/tasks/manager_based/beyondmimic/rpo_beyondmimic_env_cfg.py'


def configure_text(source, motion_path):
    tree = ast.parse(source)
    assignments = [n for n in ast.walk(tree) if isinstance(n, ast.Assign)
                   and len(n.targets) == 1 and ast.unparse(n.targets[0]) == 'self.commands.motion.motion_file']
    if len(assignments) != 1:
        raise ValueError('Expected exactly one motion_file assignment')
    value = assignments[0].value
    if not isinstance(value, ast.Call) or 'yundong1.npz' not in ast.unparse(value):
        raise ValueError('Expected pristine official yundong1.npz configuration')
    lines = source.splitlines(keepends=True)
    start = sum(map(len, lines[:value.lineno - 1])) + value.col_offset
    end = sum(map(len, lines[:value.end_lineno - 1])) + value.end_col_offset
    changed = source[:start] + repr(motion_path) + source[end:]
    ast.parse(changed)
    return changed


def configure(package, train, clip):
    package, train = package.resolve(), train.resolve()
    verify(package)
    settings = json.loads((package / 'training_config.json').read_text(encoding='utf-8'))
    selected = settings['motion_file'] if clip is None else clip
    manifest = json.loads((package / 'data/manifest.json').read_text(encoding='utf-8'))
    if selected not in {entry['file'] for entry in manifest['clips']}:
        raise ValueError('Clip is not in the validated dataset')
    quality = json.loads((package / 'data/validation_report.json').read_text(encoding='utf-8'))
    if quality['status'] != 'static_geometry_validated' or selected not in {entry['file'] for entry in quality['clips']}:
        raise ValueError('Clip lacks validation evidence')
    for relative, revision in settings['source_revisions'].items():
        actual = subprocess.check_output(['git', '-C', str(train / relative), 'rev-parse', 'HEAD'], text=True).strip()
        if actual != revision:
            raise ValueError(f'Revision mismatch: {relative}')
    lab = train / 'robolab'
    target = lab / CONFIG_PATH
    original = target.read_bytes()
    committed = subprocess.check_output(['git', '-C', str(lab), 'show', f'HEAD:{CONFIG_PATH}'])
    # git's Windows checkout may use CRLF; preserve the exact original bytes in backup.
    source = original.decode('utf-8').replace('\r\n', '\n')
    if source != committed.decode('utf-8').replace('\r\n', '\n'):
        raise ValueError('Refusing to overwrite modified training config')
    motion = (package / 'data' / selected).as_posix()
    changed = configure_text(source, motion).encode('utf-8')
    backup = target.with_suffix('.py.task012-original')
    temporary = target.with_suffix('.py.task012-new')
    with backup.open('xb') as stream:
        stream.write(original)
    with temporary.open('xb') as stream:
        stream.write(changed)
    temporary.replace(target)
    receipt = {'config': str(target), 'backup': str(backup), 'motion_file': motion,
               'original_sha256': hashlib.sha256(original).hexdigest(),
               'configured_sha256': hashlib.sha256(changed).hexdigest(), 'training_started': False}
    print(json.dumps(receipt, indent=2))


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--package', type=Path, default=Path(__file__).resolve().parents[2])
    parser.add_argument('--train-repo', type=Path, required=True)
    parser.add_argument('--clip', help='Exact manifest filename; default comes from training_config.json')
    args = parser.parse_args()
    configure(args.package, args.train_repo, args.clip)
