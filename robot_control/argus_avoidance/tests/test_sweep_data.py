"""Offline import boundaries and compatibility for stopped sweep helpers."""

import json
import math
import subprocess
import sys
import unittest

from argus_avoidance.c1 import Sweep
from argus_avoidance.v3 import relative, shadow, stationary_capture, sweep_data, travel32


class SweepDataTests(unittest.TestCase):
    def test_navigation_and_replay_import_without_legacy_transports(self):
        code = """
import importlib.abc
import sys

blocked = {
    'serial', 'argus_avoidance.c1_bridge', 'argus_avoidance.follow',
    'argus_avoidance.manual_guard', 'argus_avoidance.serial_control',
    'argus_avoidance.v3.floor_check', 'argus_avoidance.v3.shadow',
    'argus_avoidance.v3.stationary_capture', 'argus_avoidance.v3.travel32',
    'argus_avoidance.v33.control', 'argus_avoidance.v33.manual',
    'argus_avoidance.v33.server',
}

class BlockTransports(importlib.abc.MetaPathFinder):
    def find_spec(self, fullname, path=None, target=None):
        if any(fullname == name or fullname.startswith(name + '.') for name in blocked):
            raise ImportError(f'Unexpected transport import: {fullname}')

sys.meta_path.insert(0, BlockTransports())
from argus_avoidance.v33 import navigation, replay

assert replay.Navigation is navigation.Navigation
assert not blocked.intersection(sys.modules)
"""
        result = subprocess.run([sys.executable, '-B', '-c', code], capture_output=True,
                                text=True, timeout=20)
        self.assertEqual(result.returncode, 0, result.stderr)

    def test_original_imports_are_aliases_of_the_shared_helpers(self):
        for name in ('Measurement', 'reject', 'record', 'unpack'):
            self.assertIs(getattr(shadow, name), getattr(sweep_data, name))
        for module, names in ((stationary_capture, ('FORMAT', 'record', 'reject')),
                              (travel32, ('FORMAT', 'reject', 'unpack'))):
            for name in names:
                self.assertIs(getattr(module, name), getattr(sweep_data, name))
        self.assertIs(travel32.compose, relative.compose)
        self.assertIs(shadow.Sweep, Sweep)

    def test_null_sector_roundtrips_using_existing_format_and_type(self):
        original = Sweep(3, 1., 1.08, (math.nan, *([1.2] * 71)), 360)
        row = sweep_data.record(original)
        self.assertIsNone(row['ranges'][0])
        restored = sweep_data.unpack(json.loads(json.dumps(row, allow_nan=False)))
        self.assertIs(type(restored), Sweep)
        self.assertTrue(math.isnan(restored.ranges[0]))
        self.assertEqual(sweep_data.record(restored), row)
        self.assertEqual(sweep_data.reject(restored, 1.10, 2, .98), 'incomplete')
        self.assertIsNone(sweep_data.record(None))
        self.assertIsNone(sweep_data.unpack(None))


if __name__ == '__main__':
    unittest.main()
