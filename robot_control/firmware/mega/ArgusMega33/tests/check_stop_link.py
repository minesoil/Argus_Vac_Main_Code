"""Connect the V3.3 Python client to the actual sketch using only a host process.

The sketch uses fake EEPROM and steppers. A virtual serial link exchanges
bytes through anonymous pipes. No USB adapter, server, or hardware is used.
Run with -B from any directory. Pass --json for the measured case table.
"""

import argparse
from contextlib import contextmanager
from dataclasses import dataclass, replace
import json
from pathlib import Path
import queue
import subprocess
import sys
import tempfile
import threading
from types import SimpleNamespace
from unittest.mock import patch


TESTS = Path(__file__).resolve().parent
SKETCH = TESTS.parent
sys.path.insert(0, str(SKETCH.parents[2] / "argus_avoidance"))
from argus_avoidance.v33 import manual, mega


DRIVE_US = 10_000
STOP_US = 50_000
ACK_TIMEOUT_US = 150_000
DIRECTIONS = ((30, -12), (-22, 55), (10, 10), (-60, -60))
CLOCK_OFFSETS_MS = (0, 2**32 - 137)


@dataclass(frozen=True)
class Case:
    name: str
    confirmed: bool
    nonzero_on_return: bool
    nonzero_at_349: bool
    reply_delay_us: int = 0


CASES = (
    Case("normal", True, False, False),
    Case("lost_request", False, True, True),
    Case("short_request", False, True, True),
    Case("lost_ack", False, False, False),
    Case("delayed_request", False, True, False),
    Case("ack_before", True, False, False, 149_999),
    Case("ack_at", False, False, False, 150_000),
    Case("ack_after", False, False, False, 150_001),
)


@dataclass(frozen=True)
class Board:
    boot: int
    epoch: int
    armed: int
    sequence: int
    left: int
    right: int
    rate_left: float
    rate_right: float
    printed_left: float
    printed_right: float
    reply: bytes

    @property
    def has_rate(self):
        return bool(self.rate_left or self.rate_right)

    @property
    def stopped(self):
        return (not self.armed and self.sequence == self.left == self.right == 0
                and not self.has_rate)

    def check_stop_reply(self, packet):
        assert self.reply, "Stop reply missing before transport filtering"
        assert self.stopped and self.printed_left == self.printed_right == 0
        request = bytes(b & 127 for b in packet).decode("ascii").split(",")
        assert request[0] == "@S" and len(request) == 7
        assert mega._decode(self.reply) == ("S", self.boot, self.epoch, int(request[3]), 0, 0)


@contextmanager
def sketch(executable, offset_ms):
    """Start a fresh sketch for each case. Bound the wait for every reply."""
    child = subprocess.Popen([str(executable)], stdin=subprocess.PIPE, stdout=subprocess.PIPE,
                             text=True, bufsize=1, encoding="ascii")
    responses = queue.Queue()

    def pump():
        try:
            for line in child.stdout:
                responses.put(line)
        finally:
            responses.put("")

    thread = threading.Thread(target=pump, daemon=True)
    thread.start()

    def exchange(now_us, packet=b""):
        stamp = (offset_ms + now_us // 1000) % 2**32
        data = packet.hex().upper() if packet else "-"
        child.stdin.write(f"{stamp} {data}\n")
        child.stdin.flush()
        try:
            parts = responses.get(timeout=3).split()
        except queue.Empty:
            raise TimeoutError("Sketch fixture did not answer") from None
        assert len(parts) == 11, "Invalid sketch fixture result"
        reply = bytes.fromhex(parts[-1]) if parts[-1] != "-" else b""
        return Board(*map(int, parts[:6]), *map(float, parts[6:10]), reply)

    try:
        yield exchange
    finally:
        try:
            child.stdin.close()
            code = child.wait(timeout=3)
        except subprocess.TimeoutExpired:
            child.kill()
            child.wait(timeout=3)
            raise
        finally:
            thread.join(3)
            child.stdout.close()
        assert code == 0 and not thread.is_alive()


class MemoryLink:
    """Inject exactly one transport event on the operator's Stop."""

    def __init__(self, exchange):
        self.exchange = exchange
        self.now_us = 0
        self.case = None
        self.ready_us = 0
        self.response = bytearray()
        self.events = []
        self.saved_drive = self.saved_stop = self.board = None

    def factory(self, **options):
        assert options["port"] is None and options["timeout"] == .002
        assert options["write_timeout"] == ACK_TIMEOUT_US / 1e6
        return self

    def open(self):
        assert self.port == "in-memory"

    def close(self):
        pass

    def now(self):
        return self.now_us / 1e6

    def visit(self, now_us, packet=b""):
        assert self.now_us <= now_us
        self.now_us = now_us
        self.board = self.exchange(now_us, packet)
        return self.board

    def write(self, packet):
        assert isinstance(packet, bytes) and all(b >= 128 for b in packet)
        command = chr(packet[1] & 127)
        self.events.append(command)
        if command == "D":
            self.saved_drive = packet
        case = None
        if command == "S" and self.case:
            case, self.case = self.case, None
            self.saved_stop = packet

        delivered = packet
        fault = case.name if case else None
        if fault in ("lost_request", "delayed_request"):
            delivered = b""
        elif fault == "short_request":
            delivered = packet[:-1]  # The terminator is lost after a successful local write.
        board = self.visit(self.now_us, delivered)
        self.ready_us = self.now_us + (case.reply_delay_us if case else 0)
        if command == "S":
            if delivered != packet:
                assert not board.reply
            else:
                board.check_stop_reply(packet)
        if fault != "lost_ack":
            self.response.extend(board.reply)
        return len(packet)

    def read(self, size):
        assert size == 1
        if self.response and self.now_us < self.ready_us:
            self.visit(min(self.now_us + 2000, self.ready_us))
        elif not self.response:
            self.visit(self.now_us + 2000)
        if self.response and self.now_us >= self.ready_us:
            return bytes([self.response.pop(0)])
        return b""


class MemoryMega(manual.ManualMega):
    def link_current(self):
        # Keep the adapter present. Only the byte transport is under test.
        return True


def denied(callback):
    try:
        callback()
    except PermissionError:
        return
    raise AssertionError("Command accepted after revocation")


def begin_trial(link, logical):
    """Get one accepted Drive and the next valid sequence in this simulated session."""
    motor = MemoryMega("in-memory", serial_factory=link.factory)
    motor.stop()
    assert motor.stopped_identity() == motor.confirmed_stop
    host = manual.ManualControl(motor, clock=link.now)
    link.visit(2000)
    session = host.request("/manual/arm", dict(epoch=host.epoch))["session"]
    link.visit(DRIVE_US)
    left, right = logical
    cmd = dict(session=session, seq=1, l=left, r=right)
    host.request("/drive", cmd)
    assert link.events == ["S", "Q", "Q", "S", "A", "D"]
    moving = link.visit(30_000)
    assert moving.armed and moving.sequence == 1
    assert (moving.left, moving.right) == (-right, -left)
    assert moving.rate_left * (-right) > 0 and moving.rate_right * left > 0
    next_drive = mega._frame("D", moving.boot, moving.epoch, 2, -right, -left)
    return motor, host, dict(cmd, seq=2), next_drive


def exercise(exchange, case, logical):
    link = MemoryLink(exchange)
    with patch.object(mega, "time", SimpleNamespace(monotonic=link.now)):
        motor, host, cmd, next_drive = begin_trial(link, logical)

        link.visit(STOP_US)
        link.case = case
        try:
            host.request("/stop", {})
        except mega.MegaError as exc:
            assert not case.confirmed and "timed out" in str(exc)
        else:
            assert case.confirmed
        elapsed = link.now_us - STOP_US
        assert elapsed == (case.reply_delay_us if case.confirmed else ACK_TIMEOUT_US)
        assert host.session is None and motor.session is None
        assert (motor.confirmed_stop is not None) == case.confirmed
        seen = host.state()
        assert seen["mode"] == "stopped" and seen["left"] == seen["right"] == 0
        assert seen["max_auto_percent"] == 0 and seen["stop_confirmed"] is case.confirmed
        assert seen["available"] == (["manual"] if case.confirmed else [])
        assert link.board.has_rate == case.nonzero_on_return
        assert link.board.stopped != case.nonzero_on_return
        assert link.events[-1] == "S"
        at_return = link.board
        sent = len(link.events)

        # Even a newly received request must not revive the old session.
        link.visit(link.now_us + 1000)
        denied(lambda: host.request("/drive", cmd))
        if case.confirmed:
            # This sequence has not yet been used, and the old lease would
            # still be valid had the Stop not reached the sketch.
            assert link.now_us < DRIVE_US + 350_000
            refused = link.visit(link.now_us, next_drive)
            assert not refused.reply and refused.stopped
        if not case.confirmed:
            denied(lambda: host.request("/manual/arm", dict(epoch=host.epoch)))
        assert len(link.events) == sent
        if case.name == "delayed_request":
            delayed = link.visit(230_000, link.saved_stop)
            delayed.check_stop_reply(link.saved_stop)
            assert not host.state()["stop_confirmed"]

        before = link.visit(DRIVE_US + 349_000)
        at = link.visit(DRIVE_US + 350_000)
        assert before.has_rate == case.nonzero_at_349
        assert at.stopped
        stale = link.visit(DRIVE_US + 351_000, link.saved_drive)
        assert not stale.reply and stale.stopped
        assert host.state()["stop_confirmed"] is case.confirmed
        if case.confirmed:
            # The stale frame caused another epoch change on the board.
            # The host must recheck identity before issuing a new Arm.
            try:
                host.request("/manual/arm", dict(epoch=host.epoch))
            except OSError as exc:
                assert "identity changed" in str(exc)
            else:
                raise AssertionError("Arm accepted after an epoch change")
            assert host.state()["available"] == [] and host.session is None
            assert link.events[sent:] == ["Q", "S"]
        motor.close()
        return dict(host_wait_us=elapsed, host_stop_confirmed=seen["stop_confirmed"],
                    unused_sequence_refused_before_expiry=True if case.confirmed else None,
                    nonzero_at_return=at_return.has_rate, nonzero_at_349=before.has_rate,
                    zero_at_350=at.stopped)


def check_renewal(executable, case, offset, logical):
    """Without Stop, the same sequence must renew at the same simulated time."""
    with sketch(executable, offset) as exchange:
        link = MemoryLink(exchange)
        with patch.object(mega, "time", SimpleNamespace(monotonic=link.now)):
            motor, host, cmd, next_drive = begin_trial(link, logical)
            link.visit(STOP_US + case.reply_delay_us + 1000)
            host.request("/drive", cmd)
            assert link.saved_drive == next_drive
            assert link.board.armed and link.board.sequence == 2 and link.board.has_rate
            motor.close()
            assert link.board.stopped


def check_fixture(executable):
    """Deliberately suppress a required Stop print."""
    with sketch(executable, 0) as exchange:
        def without_print(now_us, packet=b""):
            state = exchange(now_us, packet)
            if now_us == STOP_US and packet and (packet[1] & 127) == ord("S"):
                assert state.reply and state.stopped
                return replace(state, reply=b"")
            return state

        lost_ack = next(case for case in CASES if case.name == "lost_ack")
        try:
            exercise(without_print, lost_ack, DIRECTIONS[0])
        except AssertionError as exc:
            assert str(exc) == "Stop reply missing before transport filtering"
            return
        raise AssertionError("Missing Stop print went undetected")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--json", action="store_true", help="Show one result per delivery pattern")
    args = parser.parse_args()
    results = {}
    count = 0
    renewals = 0
    with tempfile.TemporaryDirectory(prefix="argus-stop-link-") as tmp:
        executable = Path(tmp) / ("sketch.exe" if sys.platform == "win32" else "sketch")
        subprocess.run(["g++", "-std=c++17", "-I", str(SKETCH), "-I", str(TESTS / "stubs"),
                        str(TESTS / "sketch_fixture.cpp"), "-o", str(executable)],
                       check=True, timeout=60, stdin=subprocess.DEVNULL)
        check_fixture(executable)
        for case in CASES:
            for offset in CLOCK_OFFSETS_MS:
                for logical in DIRECTIONS:
                    try:
                        if case.confirmed:
                            check_renewal(executable, case, offset, logical)
                            renewals += 1
                        with sketch(executable, offset) as exchange:
                            result = exercise(exchange, case, logical)
                        assert result == results.setdefault(case.name, result)
                        count += 1
                    except Exception as exc:
                        raise RuntimeError(f"{case.name}, clock offset {offset}, targets {logical}") from exc
    if args.json:
        print(json.dumps(dict(cases=count, matched_renewals=renewals, patterns=results,
                              drive_us=DRIVE_US, stop_us=STOP_US,
                              clock_offsets_ms=CLOCK_OFFSETS_MS, targets=DIRECTIONS), indent=2))
    else:
        print(f"PASS V3.3 Python and Mega sketch: {count} offline Stop and replay checks")


if __name__ == "__main__":
    if not __debug__:
        sys.exit("Run without -O to enable the checks.")
    main()
