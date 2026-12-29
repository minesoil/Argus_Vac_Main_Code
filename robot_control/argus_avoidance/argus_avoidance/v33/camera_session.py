"""Bound the camera collector independently of the LiDAR reader."""

import json
import multiprocessing
import select
import socket
import time


_MAX_ROWS = 100
_MAX_ROW_BYTES = 512
_POLL_INTERVAL = 0.025
_WINDOW_SECONDS = 3.
_NORMAL = {"window_closed", "acquisition_limit", "time_limit"}
_COLLECTOR_TERMINATIONS = _NORMAL | {
    "capture_clock_unavailable", "clock_regression", "clock_unavailable",
    "sequence_regressed", "watchdog_unavailable",
}
_CHILD_TERMINATIONS = _COLLECTOR_TERMINATIONS | {"startup_failed", "collection_failed"}


def _camera_worker(connection, collector, deadline):
    with connection:
        ready = False
        rows_sent = 0

        def stopped():
            # The parent sends no data. A readable socket signals its shutdown.
            return bool(select.select([connection], [], [], 0)[0])

        def emit(row):
            nonlocal rows_sent
            encoded = json.dumps(row, allow_nan=False, separators=(",", ":")).encode()
            if not isinstance(row, dict) or len(encoded) > _MAX_ROW_BYTES or rows_sent >= _MAX_ROWS:
                raise ValueError("invalid camera row")
            connection.sendall(b"D" + encoded + b"\n")
            rows_sent += 1

        try:
            if collector is None:
                from .onboard_camera import collect

            connection.sendall(b"R\n")
            ready = True
            if collector is None:
                result = collect(emit, stopped, window_deadline=deadline)
            else:
                result = collector(emit, stopped)
            if result not in _COLLECTOR_TERMINATIONS:
                result = "collection_failed"
        except Exception:
            result = "collection_failed" if ready else "startup_failed"

        try:
            connection.sendall(b"T" + result.encode("ascii") + b"\n")
        except OSError:
            pass


class CameraSession:
    """Collect bounded numeric rows while the caller reads LiDAR."""

    def __init__(self, cancelled, *, collector=None, startup_timeout=2.5, stop_timeout=0.35):
        self.rows = []
        self.termination = None
        self.deadline = None
        self.ready_at = None
        self._cancelled = cancelled
        self._collector = collector
        self._startup_timeout = startup_timeout
        self._stop_timeout = stop_timeout
        self._process = None
        self._connection = None
        self._buffer = bytearray()
        self._eof = False

    def __enter__(self):
        try:
            if self._cancelled():
                self.termination = "cancelled"
                return self
            started = time.monotonic()
            self.deadline = started + _WINDOW_SECONDS
            self._start()
            if self.termination is None:
                self._await_ready(min(self.deadline, started + self._startup_timeout))
        except BaseException:
            self._close()
            raise
        if self.termination is not None:
            self._close()
        return self

    def _start(self):
        try:
            self._connection, child_connection = socket.socketpair()
            with child_connection:
                self._connection.setblocking(False)
                self._process = multiprocessing.get_context("spawn").Process(
                    target=_camera_worker,
                    args=(child_connection, self._collector, self.deadline),
                    daemon=True,
                )
                self._process.start()
        except Exception:
            self.termination = "startup_failed"

    def _await_ready(self, deadline):
        while self.ready_at is None and self.termination is None:
            if self._cancelled():
                self.termination = "cancelled"
            elif self._eof:
                self.termination = "startup_failed"
            elif time.monotonic() >= deadline:
                self.termination = "startup_timeout"
            else:
                self._receive(deadline, limit=2)

    def _receive(self, deadline, *, limit=4096):
        try:
            timeout = min(_POLL_INTERVAL, max(0, deadline - time.monotonic()))
            if not select.select([self._connection], [], [], timeout)[0]:
                return
            chunk = self._connection.recv(limit)
        except BlockingIOError:
            return
        except ConnectionResetError:
            chunk = b""
        except OSError:
            if self.termination is None or self.termination in _NORMAL:
                self.termination = "transport_failed"
            self._eof = True
            return
        if not chunk:
            self._eof = True
            if self._buffer:
                self.termination = "transport_failed"
            return

        self._buffer.extend(chunk)
        try:
            while (end := self._buffer.find(b"\n")) >= 0:
                self._handle_message(bytes(self._buffer[:end]))
                del self._buffer[:end + 1]
            if len(self._buffer) > _MAX_ROW_BYTES + 1:
                raise ValueError("oversized camera message")
        except (ValueError, RecursionError):
            self.termination = "transport_failed"
            self._eof = True

    def _handle_message(self, message):
        if self.termination is not None:
            raise ValueError("message after camera termination")
        if message == b"R" and self.ready_at is None:
            self.ready_at = time.monotonic()
        elif message.startswith(b"D") and self.ready_at is not None:
            if len(self.rows) >= _MAX_ROWS or len(message) > _MAX_ROW_BYTES + 1:
                raise ValueError("oversized camera data")
            row = json.loads(message[1:])
            if not isinstance(row, dict):
                raise ValueError("invalid camera data")
            self.rows.append(row)
        elif message.startswith(b"T"):
            result = message[1:].decode("ascii")
            allowed = (_CHILD_TERMINATIONS - {"startup_failed"}
                       if self.ready_at is not None else {"startup_failed"})
            if result not in allowed:
                raise ValueError("invalid camera termination")
            self.termination = result
        else:
            raise ValueError("unexpected camera message")

    def __exit__(self, exc_type, exc_value, traceback):
        try:
            if self._connection is not None:
                self._stop()
                if exc_type is None and self.termination in _NORMAL and self._cancelled():
                    self.termination = "cancelled"
        finally:
            self._close()

    def _stop(self):
        deadline = time.monotonic() + self._stop_timeout
        try:
            self._connection.shutdown(socket.SHUT_WR)
        except OSError:
            # The camera may have already closed its endpoint after sending results.
            pass
        while not self._eof and time.monotonic() < deadline:
            self._receive(deadline)
        self._process.join(max(0, deadline - time.monotonic()))
        if self._process.is_alive():
            if self.termination is None or self.termination in _NORMAL:
                self.termination = "stop_timeout"
        elif not self._eof and (self.termination is None or self.termination in _NORMAL):
            self.termination = "stop_timeout"
        elif self.termination is None or (
            self.termination in _NORMAL and self._process.exitcode != 0
        ):
            self.termination = "collection_failed"

    def _close(self):
        if self._connection is not None:
            self._connection.close()
            self._connection = None
        if self._process is None:
            return
        try:
            if self._process.pid is not None and self._process.is_alive():
                self._process.terminate()
                self._process.join(self._stop_timeout)
                if self._process.is_alive():
                    self._process.kill()
                    self._process.join(self._stop_timeout)
            self._process.close()
        except (OSError, ValueError):
            self.termination = "cleanup_failed"
        self._process = None
