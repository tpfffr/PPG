"""Validate OTA orchestration without connecting to or modifying a device."""
import os
from pathlib import Path
import subprocess
import tempfile
import unittest

SCRIPT = Path(__file__).resolve().parents[1] / 'scripts/ble_ota_update.sh'
MOCK = '''#!/usr/bin/env python3
import os, pathlib, sys
root = pathlib.Path(os.environ['MOCK_STATE'])
a = sys.argv[1:]
command = a[4:]
with (root/'calls').open('a') as f: f.write(' '.join(command)+'\\n')
mode = os.environ.get('MOCK_MODE','ok')
if command[:2] == ['image','upload']:
    if mode == 'upload_fail': sys.exit(1)
    (root/'uploaded').touch()
elif command[:2] == ['image','test']:
    assert command[2] == 'bbbb'
elif command == ['reset']:
    (root/'rebooted').touch()
elif command == ['image','confirm']:
    (root/'confirmed').touch()
elif command == ['image','list']:
    booted = (root/'rebooted').exists()
    active = 'aaaa' if not booted or mode == 'wrong_image' else 'bbbb'
    flags = 'active'
    if not booted or ((root/'confirmed').exists() and mode != 'confirm_fail'):
        flags += ' confirmed'
    print('Images:\\n image=0 slot=0\\n    version: 1.0.0\\n    bootable: true\\n    flags: '+flags+'\\n    hash: '+active)
    if (root/'uploaded').exists():
        print(' image=0 slot=1\\n    version: 1.0.1\\n    bootable: true\\n    flags: \\n    hash: bbbb')
else:
    sys.exit(2)
'''


class OtaTests(unittest.TestCase):
    def run_update(self, mode='ok', extra=()):
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            mock = root/'mcumgr'
            mock.write_text(MOCK)
            mock.chmod(0o755)
            image = root/'image.bin'
            image.write_bytes(b'test image')
            env = dict(os.environ, MCUMGR_BIN=str(mock), MOCK_STATE=tmp, MOCK_MODE=mode)
            result = subprocess.run(['bash', str(SCRIPT), '--image', str(image), '--wait', '1', *extra],
                                    env=env, capture_output=True, text=True)
            return result, (root/'calls').read_text() if (root/'calls').exists() else ''

    def test_confirm_success(self):
        result, calls = self.run_update()
        self.assertEqual(result.returncode, 0, result.stderr)
        self.assertIn('image test bbbb\nreset\n', calls)
        self.assertIn('image confirm', calls)

    def test_skip_confirm(self):
        result, calls = self.run_update(extra=('--skip-confirm',))
        self.assertEqual(result.returncode, 0, result.stderr)
        self.assertNotIn('image confirm', calls)

    def test_wrong_active_image_is_not_confirmed(self):
        result, calls = self.run_update('wrong_image')
        self.assertNotEqual(result.returncode, 0)
        self.assertNotIn('image confirm', calls)

    def test_confirmation_must_persist(self):
        result, _ = self.run_update('confirm_fail')
        self.assertNotEqual(result.returncode, 0)
        self.assertIn('Confirmation failed', result.stderr)

    def test_upload_failure_does_not_reset(self):
        result, calls = self.run_update('upload_fail')
        self.assertNotEqual(result.returncode, 0)
        self.assertNotIn('reset', calls)

    def test_invalid_args(self):
        for args in (('--wait','0'), ('--wait','bad'), ('--peer',), ('--image',)):
            result = subprocess.run(['bash', str(SCRIPT), *args], capture_output=True)
            self.assertNotEqual(result.returncode, 0)


if __name__ == '__main__':
    unittest.main()
