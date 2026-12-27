"""Opt-in local export of one cached C1 sweep per authenticated connection."""

import json
import math
import os
from pathlib import Path
import socket
import stat
import struct
import threading
import time
import uuid

from ..c1 import Sweep
from .sensors import sweep_packet


FORMAT = 'argus-c1-sweep-v1'
MAX_RECORD = 4096
SOCKET_TIMEOUT = .10
ACCEPT_INTERVAL = .04
PEER = struct.Struct('iII')


def finite_number(value):
    return type(value) in (int, float) and math.isfinite(value)


def encode_latest(sweep, pose, generation, now):
    if not isinstance(sweep, Sweep):
        raise ValueError('C1 sweep unavailable')
    if (type(sweep.sequence) is not int or sweep.sequence <= 0
            or type(sweep.nodes) is not int or sweep.nodes < 100
            or not all(map(finite_number, (sweep.started, sweep.finished, now)))
            or sweep.started < 0 or type(sweep.ranges) is not tuple or len(sweep.ranges) != 72):
        raise ValueError('Invalid C1 sweep')
    if not all(type(value) in (int, float) and (math.isnan(value) or .05 <= value <= 12.)
               for value in sweep.ranges):
        raise ValueError('Invalid C1 ranges')
    packet = dict(format=FORMAT, generation=generation, served_at=now, pose=pose)
    packet.update(sweep_packet(sweep, now))
    record = json.dumps(packet, allow_nan=False, separators=(',', ':')).encode('utf-8') + b'\n'
    if len(record) > MAX_RECORD:
        raise ValueError('C1 record exceeds limit')
    return record


def owned_directory(path, uid):
    if not path.is_absolute() or path.resolve(strict=True) != path:
        raise ValueError('Use an absolute socket path in a private directory')
    info = path.stat()
    if not stat.S_ISDIR(info.st_mode) or stat.S_IMODE(info.st_mode) != 0o700 or info.st_uid != uid:
        raise PermissionError('Socket directory must be owned and mode 0700')


class SweepExport:
    def __init__(self, path, latest, pose, *, clock=time.monotonic):
        if len(pose) != 3 or not all(map(finite_number, pose)):
            raise ValueError('Expected a finite C1 pose')
        self.path = Path(path)
        self.latest = latest
        self.pose = tuple(pose)
        self.clock = clock
        self.generation = uuid.uuid4().hex
        self.done = threading.Event()
        self.listener = self.worker = self.identity = None

    def start(self):
        if not hasattr(socket, 'SO_PEERCRED') or not hasattr(os, 'geteuid'):
            raise OSError('Local peer authentication unavailable')
        uid = os.geteuid()
        owned_directory(self.path.parent, uid)
        try:
            self.path.lstat()
        except FileNotFoundError:
            pass
        else:
            raise FileExistsError('Sweep socket path is occupied')

        listener = socket.socket(socket.AF_UNIX, socket.SOCK_STREAM)
        self.listener = listener
        try:
            listener.bind(str(self.path))
            info = self.path.lstat()
            if not stat.S_ISSOCK(info.st_mode) or info.st_uid != uid:
                raise PermissionError('Unexpected sweep socket path')
            self.identity = (info.st_dev, info.st_ino)
            self.path.chmod(0o600)
            listener.settimeout(SOCKET_TIMEOUT)
            listener.listen(1)
            worker = threading.Thread(target=self.serve, args=(listener, uid), daemon=True)
            worker.start()
            self.worker = worker
        except (OSError, RuntimeError, ValueError, NotImplementedError):
            self.close()
            raise

    def serve(self, listener, uid):
        while not self.done.is_set():
            try:
                connection, _ = listener.accept()
            except TimeoutError:
                continue
            except OSError:
                return
            with connection:
                if not self.done.is_set():
                    self.send_latest(connection, uid)
            self.done.wait(ACCEPT_INTERVAL)

    def send_latest(self, connection, uid):
        try:
            connection.settimeout(SOCKET_TIMEOUT)
            _, peer_uid, _ = PEER.unpack(connection.getsockopt(socket.SOL_SOCKET, socket.SO_PEERCRED,
                                                               PEER.size))
            if peer_uid != uid:
                return
            sweep = self.latest()
            record = encode_latest(sweep, self.pose, self.generation, self.clock())
            connection.sendall(record)
        except (OSError, ValueError, OverflowError, struct.error):
            return

    def close(self):
        self.done.set()
        if self.identity is not None:
            try:
                info = self.path.lstat()
                if stat.S_ISSOCK(info.st_mode) and (info.st_dev, info.st_ino) == self.identity:
                    self.path.unlink()
            except OSError:
                pass
            self.identity = None
        if self.listener is not None:
            self.listener.close()
        if self.worker is not None:
            self.worker.join(timeout=2 * SOCKET_TIMEOUT + ACCEPT_INTERVAL)
