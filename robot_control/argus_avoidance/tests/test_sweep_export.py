"""Offline and isolated Unix socket tests for the cached sweep export."""

from dataclasses import replace
import json
import math
import os
from pathlib import Path
import socket
import stat
from tempfile import TemporaryDirectory
from types import SimpleNamespace
import unittest
from unittest.mock import MagicMock, Mock, patch

from argus_avoidance.c1 import Sweep
from argus_avoidance.v33 import manual, sweep_export


POSE = (7.5, .08, 0.)
SWEEP = Sweep(9, 99.880000123, 99.990000432, (math.nan,) + (2.,) * 71, 510)


class ExportRecordTests(unittest.TestCase):
    def test_wire_record_copies_native_sweep_and_keeps_missing_bin_unknown(self):
        record = sweep_export.encode_latest(SWEEP, POSE, 'f' * 32, 100.)
        self.assertLessEqual(len(record), sweep_export.MAX_RECORD)
        self.assertTrue(record.endswith(b'\n'))
        packet = json.loads(record)
        self.assertEqual(set(packet), {'format', 'generation', 'served_at', 'pose', 'sweep'})
        self.assertEqual(packet['format'], 'argus-c1-sweep-v1')
        self.assertEqual(packet['generation'], 'f' * 32)
        self.assertEqual(packet['served_at'], 100.)
        self.assertEqual(packet['pose'], list(POSE))
        self.assertEqual(packet['sweep'], dict(sequence=9, started=SWEEP.started, finished=SWEEP.finished,
                                               nodes=510, ranges=[None] + [2.] * 71))

    def test_malformed_stale_or_future_sweeps_are_rejected(self):
        examples = (None, replace(SWEEP, sequence=True), replace(SWEEP, nodes=99),
                    replace(SWEEP, finished=100.01), replace(SWEEP, started=99.5),
                    replace(SWEEP, started=SWEEP.finished), replace(SWEEP, ranges=(2.,) * 71),
                    replace(SWEEP, ranges=(math.inf,) * 72), replace(SWEEP, ranges=(True,) * 72))
        for value in examples:
            with self.subTest(value=value), self.assertRaises((OSError, ValueError)):
                sweep_export.encode_latest(value, POSE, 'f' * 32, 100.)

    def test_uid_is_checked_before_cached_data_is_read(self):
        for uid in (42, 99):
            with self.subTest(uid=uid):
                source = Mock(return_value=SWEEP)
                exporter = sweep_export.SweepExport(Path('unused.sock'), source, POSE, clock=lambda: 100.)
                connection = Mock()
                connection.getsockopt.return_value = sweep_export.PEER.pack(12345, uid, 1)
                with patch.object(socket, 'SO_PEERCRED', 17, create=True):
                    exporter.send_latest(connection, uid=42)
                connection.settimeout.assert_called_once_with(sweep_export.SOCKET_TIMEOUT)
                connection.getsockopt.assert_called_once_with(socket.SOL_SOCKET, 17, sweep_export.PEER.size)
                connection.recv.assert_not_called()
                if uid == 42:
                    source.assert_called_once_with()
                    connection.sendall.assert_called_once()
                else:
                    source.assert_not_called()
                    connection.sendall.assert_not_called()

    def test_unavailable_source_and_broken_connection_do_not_escape(self):
        exporter = sweep_export.SweepExport(Path('unused.sock'), lambda: None, POSE, clock=lambda: 100.)
        connection = Mock()
        connection.getsockopt.return_value = sweep_export.PEER.pack(12345, 42, 1)
        with patch.object(socket, 'SO_PEERCRED', 17, create=True):
            exporter.send_latest(connection, 42)
            connection.sendall.assert_not_called()
            exporter.latest = lambda: SWEEP
            connection.sendall.side_effect = BrokenPipeError
            exporter.send_latest(connection, 42)
            connection.sendall.assert_called_once()

    def test_unexpected_socket_replacement_is_preserved_on_close(self):
        exporter = sweep_export.SweepExport(Path('unused.sock'), lambda: SWEEP, POSE)
        exporter.identity = (1, 8)
        exporter.listener = Mock()
        exporter.worker = Mock()
        replacement = SimpleNamespace(st_mode=stat.S_IFSOCK, st_dev=1, st_ino=9)
        with (patch.object(Path, 'lstat', return_value=replacement),
              patch.object(Path, 'unlink') as unlink):
            exporter.close()
        self.assertTrue(exporter.done.is_set())
        exporter.listener.close.assert_called_once_with()
        exporter.worker.join.assert_called_once()
        unlink.assert_not_called()

    def test_occupied_path_is_rejected_without_creating_listener(self):
        exporter = sweep_export.SweepExport(Path('unused.sock'), lambda: SWEEP, POSE)
        with (patch.object(socket, 'SO_PEERCRED', 17, create=True),
              patch.object(os, 'geteuid', return_value=42, create=True),
              patch.object(sweep_export, 'owned_directory'),
              patch.object(Path, 'lstat', return_value=object()),
              patch.object(socket, 'socket') as listener):
            with self.assertRaises(FileExistsError):
                exporter.start()
        listener.assert_not_called()


class ManualIntegrationTests(unittest.TestCase):
    def invoke(self, args, *, fails=False, missing=False):
        command = ['manual', '--profile', 'unused.json', '--cert', 'unused.crt', '--key', 'unused.key',
                   '--mega', 'unused', *args]
        motor, sensors, server = MagicMock(), MagicMock(), MagicMock()
        motor.confirmed_stop = (1, 2)
        motor.stopped_identity.return_value = motor.confirmed_stop
        sensors.profile = dict(zip(('front_deg', 'sensor_x', 'sensor_y'), POSE))
        sensors.reader.latest = SWEEP
        modules = {sweep_export.__name__: None} if missing else {}
        with (patch.object(manual.sys, 'argv', command), patch.object(manual, 'Server', return_value=server),
              patch.object(manual.ssl, 'SSLContext'), patch.object(manual, 'ManualMega', return_value=motor),
              patch.object(manual, 'RawSensors', return_value=sensors), patch.object(manual.time, 'sleep'),
              patch.object(manual.threading, 'Thread'), patch.object(Path, 'read_text', return_value='{}'),
              patch.object(sweep_export, 'SweepExport') as export,
              patch.dict(manual.sys.modules, modules), patch.object(manual.sys, 'stderr') as stderr):
            if fails:
                export.return_value.start.side_effect = OSError('private path unavailable')
            manual.main()
        if fails or missing:
            self.assertEqual(''.join(call.args[0] for call in stderr.write.call_args_list),
                             'Argus sweep export unavailable\n')
        motor.stop.assert_called_once_with()
        server.serve_forever.assert_called_once_with()
        server.server_close.assert_called_once_with()
        motor.close.assert_called_once_with()
        sensors.close.assert_called_once_with()
        return export

    def test_manual_default_creates_no_exporter(self):
        self.invoke([]).assert_not_called()

    def test_explicit_export_receives_only_latest_accessor_and_pose(self):
        export = self.invoke(['--sweep-export-socket', 'requested.sock'])
        path, latest, pose = export.call_args.args
        self.assertEqual(path, Path('requested.sock'))
        self.assertIs(latest(), SWEEP)
        self.assertEqual(pose, POSE)
        export.return_value.start.assert_called_once_with()
        export.return_value.close.assert_called_once_with()

    def test_export_failure_does_not_prevent_manual_from_serving(self):
        export = self.invoke(['--sweep-export-socket', 'requested.sock'], fails=True)
        export.return_value.close.assert_called_once_with()

    def test_missing_export_module_does_not_prevent_manual_from_serving(self):
        self.invoke(['--sweep-export-socket', 'requested.sock'], missing=True).assert_not_called()


@unittest.skipUnless(hasattr(socket, 'SO_PEERCRED') and hasattr(os, 'geteuid'), 'Linux peer credentials required')
class UnixSocketTests(unittest.TestCase):
    def test_round_trip_exact_record_and_cleanup(self):
        with TemporaryDirectory() as folder:
            path = Path(folder).resolve() / 'sweep.sock'
            exporter = sweep_export.SweepExport(path, lambda: SWEEP, POSE, clock=lambda: 100.)
            exporter.start()
            try:
                self.assertEqual(stat.S_IMODE(path.stat().st_mode), 0o600)
                with socket.socket(socket.AF_UNIX, socket.SOCK_STREAM) as client:
                    client.settimeout(.5)
                    client.connect(str(path))
                    with client.makefile('rb') as stream:
                        packet = json.loads(stream.readline(sweep_export.MAX_RECORD + 1))
                        self.assertEqual(stream.read(1), b'')
                self.assertEqual(packet['generation'], exporter.generation)
                self.assertEqual(packet['sweep']['started'], SWEEP.started)
                self.assertEqual(packet['sweep']['finished'], SWEEP.finished)
                self.assertIsNone(packet['sweep']['ranges'][0])
            finally:
                exporter.close()
            self.assertFalse(path.exists())

    def test_denies_nonprivate_and_symbolic_link_directories(self):
        with TemporaryDirectory() as folder:
            root = Path(folder).resolve()
            chmod_path = root / 'shared'
            chmod_path.mkdir(mode=0o755)
            chmod_path.chmod(0o755)
            alias = root / 'alias'
            alias.symlink_to(root, target_is_directory=True)
            for parent in (chmod_path, alias):
                exporter = sweep_export.SweepExport(parent / 'sweep.sock', lambda: SWEEP, POSE)
                with self.subTest(parent=parent), self.assertRaises((OSError, ValueError)):
                    exporter.start()
                self.assertFalse((parent / 'sweep.sock').exists())


if __name__ == '__main__':
    unittest.main()
