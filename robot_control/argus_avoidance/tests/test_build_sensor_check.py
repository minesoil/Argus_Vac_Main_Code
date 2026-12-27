"""Offline checks for the passive sensor-check delivery artifact."""

import hashlib
from pathlib import Path
import stat
import subprocess
import sys
from tempfile import TemporaryDirectory
import unittest
from zipfile import ZIP_STORED, ZipFile

from tools.build_sensor_check import build, source_bytes


EXPECTED_MEMBERS = [
    '__main__.py',
    'argus_avoidance/__init__.py',
    'argus_avoidance/core.py',
    'argus_avoidance/heading_replay.py',
    'argus_avoidance/line_preview.py',
    'argus_avoidance/straight_escape.py',
    'argus_avoidance/v3/__init__.py',
    'argus_avoidance/v3/relative.py',
    'argus_avoidance/v33/__init__.py',
    'argus_avoidance/v33/camera_health.py',
    'argus_avoidance/v33/camera_motion.py',
    'argus_avoidance/v33/passive_preflight.py',
    'argus_avoidance/v33/point_observer.py',
    'argus_avoidance/v33/relative_observer.py',
    'argus_avoidance/v33/sensor_check.py',
]
NO_SOCKET = """
import sys

def deny_socket(event, args):
    if event.startswith('socket.'):
        raise AssertionError('Offline test attempted socket access')

sys.addaudithook(deny_socket)
"""


class SensorCheckBuildTests(unittest.TestCase):
    def test_build_is_byte_identical_and_contains_only_the_fixed_source_closure(self):
        with TemporaryDirectory() as folder:
            first, second = (Path(folder) / name for name in ('first.pyz', 'second.pyz'))
            checksum = build(first)
            self.assertEqual(build(second), checksum)
            self.assertEqual(first.read_bytes(), second.read_bytes())
            self.assertEqual(hashlib.sha256(first.read_bytes()).hexdigest(), checksum)
            with ZipFile(first) as archive:
                self.assertEqual(archive.namelist(), EXPECTED_MEMBERS)
                self.assertEqual(archive.comment, b'')
                for info in archive.infolist():
                    self.assertEqual(info.compress_type, ZIP_STORED)
                    self.assertEqual(info.date_time, (1980, 1, 1, 0, 0, 0))
                    self.assertEqual(info.create_system, 3)
                    self.assertEqual(info.external_attr >> 16, stat.S_IFREG | 0o644)
                    source = archive.read(info).decode('utf-8')
                    self.assertNotIn('\r', source)
                    self.assertTrue(not source or source.endswith('\n'))

    def test_output_path_is_exclusive(self):
        with TemporaryDirectory() as folder:
            output = Path(folder) / 'existing.pyz'
            output.write_bytes(b'existing file')
            with self.assertRaises(FileExistsError):
                build(output)
            self.assertEqual(output.read_bytes(), b'existing file')

    def test_normalizes_text_across_checkout_platforms(self):
        with TemporaryDirectory() as folder:
            source = Path(folder) / 'source.py'
            source.write_bytes('label = "café"\r\nprint(label)'.encode('utf-8'))
            self.assertEqual(source_bytes(source), 'label = "café"\nprint(label)\n'.encode('utf-8'))

    def test_isolated_entry_point_help_and_disallowed_options(self):
        with TemporaryDirectory() as folder:
            app = Path(folder) / 'sensor-check.pyz'
            build(app)
            help_run = subprocess.run([sys.executable, '-I', '-B', str(app), '--help'], cwd=folder,
                                      capture_output=True, text=True, timeout=15)
            self.assertEqual(help_run.returncode, 0, help_run.stderr)
            self.assertIn('--cert', help_run.stdout)
            self.assertIn('--json', help_run.stdout)
            code = NO_SOCKET + """
import runpy
sys.argv = sys.argv[1:]
runpy.run_path(sys.argv[0], run_name='__main__')
"""
            for option in ('--host', '--url', '--port', '--socket', '--attempts'):
                with self.subTest(option=option):
                    rejected = subprocess.run([sys.executable, '-I', '-B', '-c', code, str(app),
                                               option, 'unused'], cwd=folder, capture_output=True,
                                              text=True, timeout=15)
                    self.assertEqual(rejected.returncode, 2, rejected.stderr)
                    self.assertIn(f'unrecognized arguments: {option}', rejected.stderr)
                    self.assertEqual(rejected.stdout, '')

    def test_lazy_probes_import_from_the_archive_without_contacting_a_feed(self):
        code = NO_SOCKET + """
import importlib
import importlib.util
from pathlib import Path
if any(importlib.util.find_spec(module) is None for module in ('numpy', 'cv2')):
    sys.exit(77)
archive = Path(sys.argv[1])
sys.path.insert(0, str(archive))
for name in ('sensor_check', 'point_observer', 'passive_preflight', 'relative_observer', 'camera_health'):
    module = importlib.import_module('argus_avoidance.v33.' + name)
    assert archive in Path(module.__file__).parents, module.__file__
"""
        with TemporaryDirectory() as folder:
            app = Path(folder) / 'sensor-check.pyz'
            build(app)
            result = subprocess.run([sys.executable, '-I', '-B', '-c', code, str(app)], cwd=folder,
                                    capture_output=True, text=True, timeout=20)
            if result.returncode == 77:
                self.skipTest('NumPy and OpenCV are required for the full runtime import check')
            self.assertEqual(result.returncode, 0, result.stderr)


if __name__ == '__main__':
    unittest.main()
