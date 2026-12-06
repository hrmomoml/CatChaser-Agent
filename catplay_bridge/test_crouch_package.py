import ast
import hashlib
import json
from pathlib import Path
import tempfile
import unittest

from catplay_bridge.crouch_training.configure_training import configure_text
from catplay_bridge.crouch_training.verify_package import verify


class CrouchPackageTests(unittest.TestCase):
    def test_configure_actual_upstream_source(self):
        source = (Path(__file__).parent / '.local/roboparty_train/robolab/robolab/tasks/manager_based/beyondmimic/rpo_beyondmimic_env_cfg.py').read_text(encoding='utf-8')
        changed = configure_text(source, '/training/data/crouch.npz')
        before, after = ast.parse(source), ast.parse(changed)
        for tree in (before, after):
            assignments = [n for n in ast.walk(tree) if isinstance(n, ast.Assign)
                           and ast.unparse(n.targets[0]) == 'self.commands.motion.motion_file']
            self.assertEqual(len(assignments), 1)
            if tree is after:
                self.assertEqual(assignments[0].value.value, '/training/data/crouch.npz')
            assignments[0].value = ast.Constant('normalized')
        self.assertEqual(ast.dump(before), ast.dump(after))
        with self.assertRaises(ValueError):
            configure_text(changed, '/training/other.npz')

    def test_file_integrity_tampering_and_traversal(self):
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            path = root / 'payload.txt'; path.write_bytes(b'reference')
            hashes = {'payload.txt': hashlib.sha256(path.read_bytes()).hexdigest()}
            checksum = root / 'SHA256SUMS.json'
            checksum.write_text(json.dumps(hashes), encoding='utf-8')
            self.assertEqual(verify(root), 1)
            path.write_bytes(b'corrupt')
            with self.assertRaisesRegex(ValueError, 'Hash mismatch'):
                verify(root)
            checksum.write_text(json.dumps({'../escape': '0'*64}), encoding='utf-8')
            with self.assertRaisesRegex(ValueError, 'Unsafe'):
                verify(root)
