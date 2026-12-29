import binascii
import unittest
from types import SimpleNamespace
from unittest.mock import patch

from argus_avoidance.v33 import mega
from argus_avoidance.v33.manual import ManualMega, MotionCancelled
from argus_avoidance.v33.mega import Mega, MegaError, _frame


class FakeSerial:
    def __init__(self, **kwargs):
        self.options = kwargs
        self.received = []
        self.pending = bytearray()
        self.epoch = 1
        self.drop = None
        self.corrupt = None
        self.closed = False

    def open(self):
        pass

    def close(self):
        self.closed = True

    def write(self, packet):
        assert all(value & 0x80 for value in packet)
        decoded = bytes(value & 0x7f for value in packet)
        payload, crc = decoded[1:-1].rsplit(b",", 1)
        assert crc == f"{binascii.crc_hqx(payload, 0xffff):04X}".encode()
        command, boot, epoch, sequence, left, right = payload.decode().split(",")
        self.received.append((command, int(boot), int(epoch), int(sequence), int(left), int(right)))
        if command == "S":
            self.epoch += 1
        if self.drop == command:
            return len(packet)
        reply = f"{command},7,{self.epoch},{sequence},{left},{right}".encode()
        checksum = f"{binascii.crc_hqx(reply, 0xffff):04X}".encode()
        if self.corrupt == command:
            checksum = b"XXXX"
        self.pending.extend(b"!" + reply + b"," + checksum + b"\n")
        return len(packet)

    def read(self, length):
        result = self.pending[:length]
        del self.pending[:length]
        return bytes(result)


class Mega33Test(unittest.TestCase):
    def setUp(self):
        self.mega = Mega("test", timeout=0.02, serial_factory=FakeSerial)
        self.serial = self.mega.port

    def test_high_bit_packets_inert_for_old_legacy_parser(self):
        self.assertTrue(all(value >= 128 for value in _frame("D", 1, 1, 1, 12, -12)))

    def test_logical_mapping_exactly_once_and_rearm(self):
        with self.assertRaises(MegaError):
            self.mega.drive(10, 20)
        self.assertEqual(self.mega.arm(), (7, 2))
        self.mega.drive(30, -12)
        self.assertEqual(self.serial.received[-1], ("D", 7, 2, 1, 12, -30))
        self.mega.stop()
        with self.assertRaises(MegaError):
            self.mega.drive(1, 1)
        self.assertEqual(self.mega.arm(), (7, 4))
        self.mega.drive(-8, 15)
        self.assertEqual(self.serial.received[-1], ("D", 7, 4, 1, -15, 8))

    def test_invalid_ack_revokes_session_and_attempts_stop(self):
        self.mega.arm()
        self.serial.corrupt = "D"
        with self.assertRaises(MegaError):
            self.mega.drive(10, 20)
        self.assertEqual(self.serial.received[-1][0], "S")
        with self.assertRaises(MegaError):
            self.mega.drive(10, 20)

    def test_lost_ack_revokes_session_and_attempts_stop(self):
        self.mega.arm()
        self.serial.drop = "D"
        with self.assertRaises(MegaError):
            self.mega.drive(10, 20)
        self.assertEqual(self.serial.received[-1][0], "S")
        self.assertIsNone(self.mega.session)

    def test_close_attempts_stop_even_before_arm(self):
        self.mega.close()
        self.assertTrue(self.serial.closed)
        self.assertEqual(self.serial.received[-1][0], "S")

    def test_close_closes_even_on_failed_stop(self):
        self.serial.drop = "S"
        with self.assertRaises(MegaError):
            self.mega.close()
        self.assertTrue(self.serial.closed)

    def test_identity_after_stop_and_query(self):
        self.mega.stop()
        self.assertEqual(self.mega.stopped_identity(), self.mega.confirmed_stop)
        self.assertEqual(self.serial.received[-1][0], "Q")


class TimedSerial(FakeSerial):
    def __init__(self, **kwargs):
        super().__init__(**kwargs)
        self.now = 0.0
        self.write_delays = {}
        self.newline_delays = {}
        self.second_byte_delay = 0.0
        self.bytes_read = 0
        self.write_starts = []
        self.read_gaps = {}
        self.read_ready_at = 0.0

    def write(self, packet):
        self.write_starts.append(self.now)
        size = super().write(packet)
        self.bytes_read = 0
        self.now += self.write_delays.get(self.received[-1][0], 0.0)
        return size

    def read(self, length):
        gap = self.read_gaps.pop((self.received[-1][0], self.bytes_read), 0.0)
        if gap:
            self.read_ready_at = self.now + gap
        if self.now < self.read_ready_at:
            self.now = min(self.read_ready_at, self.now + self.options["timeout"])
            if self.now < self.read_ready_at:
                return b""
        result = super().read(length)
        self.bytes_read += len(result)
        if not result:
            self.now += self.options["timeout"]
        elif self.bytes_read == 2:
            self.now += self.second_byte_delay
        elif result == b"\n":
            self.now += self.newline_delays.get(self.received[-1][0], 0.0)
        return result


class Mega33DeadlineTest(unittest.TestCase):
    def make_mega(self, motor_type=Mega):
        motor = motor_type("test", timeout=0.125, serial_factory=TimedSerial)
        clock = SimpleNamespace(monotonic=lambda: motor.port.now)
        clock_patch = patch.object(mega, "time", clock)
        clock_patch.start()
        self.addCleanup(clock_patch.stop)
        return motor

    def test_stop_ack_must_be_complete_strictly_before_deadline(self):
        for delay in (0.124, 0.125, 0.126):
            with self.subTest(delay=delay):
                motor = self.make_mega()
                motor.port.newline_delays["S"] = delay
                if delay < motor.timeout:
                    motor.stop()
                    self.assertEqual(motor.confirmed_stop, (7, 2))
                else:
                    with self.assertRaisesRegex(MegaError, "Mega S .* timed out"):
                        motor.stop()
                    self.assertIsNone(motor.confirmed_stop)
                self.assertEqual(motor.buffer, b"")

    def test_write_and_read_share_one_budget(self):
        motor = self.make_mega()
        motor.port.write_delays["S"] = 0.0625
        motor.port.newline_delays["S"] = 0.0625
        with self.assertRaisesRegex(MegaError, "Mega S .* timed out"):
            motor.stop()
        self.assertIsNone(motor.confirmed_stop)

    def test_expired_partial_ack_is_discarded(self):
        motor = self.make_mega()
        motor.port.second_byte_delay = motor.timeout
        with self.assertRaisesRegex(MegaError, "Mega S .* timed out"):
            motor.stop()
        self.assertEqual(motor.buffer, b"")

    def test_expired_write_does_not_start_a_read(self):
        motor = self.make_mega()
        motor.port.write_delays["S"] = motor.timeout
        with patch.object(motor.port, "read", wraps=motor.port.read) as read:
            with self.assertRaisesRegex(MegaError, "Mega S .* timed out"):
                motor.stop()
        read.assert_not_called()
        self.assertIsNone(motor.confirmed_stop)

    def test_validation_must_finish_before_deadline(self):
        motor = self.make_mega()
        original_decode = mega._decode

        def slow_decode(line):
            response = original_decode(line)
            motor.port.now += motor.timeout
            return response

        with patch.object(mega, "_decode", side_effect=slow_decode):
            with self.assertRaisesRegex(MegaError, "Mega S .* timed out"):
                motor.stop()
        self.assertIsNone(motor.confirmed_stop)

    def test_late_drive_revokes_session_even_if_fallback_fails(self):
        motor = self.make_mega()
        motor.arm()
        motor.port.newline_delays["D"] = motor.timeout
        motor.port.drop = "S"
        with self.assertRaisesRegex(MegaError, "Mega D .* timed out"):
            motor.drive(10, 20)
        self.assertIsNone(motor.session)
        self.assertIsNone(motor.confirmed_stop)
        with self.assertRaisesRegex(MegaError, "explicitly arm"):
            motor.drive(10, 20)
        self.assertEqual([request[0] for request in motor.port.received],
                         ["S", "A", "D", "S"])

    def test_silent_read_near_drive_deadline_delays_fallback_by_at_most_two_ms(self):
        motor = self.make_mega()
        motor.arm()
        motor.port.write_delays["D"] = motor.timeout - 0.001
        motor.port.drop = "D"
        with self.assertRaisesRegex(MegaError, "Mega D .* timed out"):
            motor.drive(10, 20)
        self.assertEqual([request[0] for request in motor.port.received[-2:]], ["D", "S"])
        drive_started, stop_started = motor.port.write_starts[-2:]
        self.assertLessEqual(stop_started - drive_started, motor.timeout + 0.002)
        self.assertEqual(motor.confirmed_stop, (7, 3))

    def test_trailing_drive_ack_cannot_confirm_fallback_stop(self):
        motor = self.make_mega()
        motor.arm()
        motor.port.write_delays["D"] = motor.timeout - 0.001
        motor.port.read_gaps["D", 2] = 0.010
        motor.port.drop = "S"
        with patch.object(mega.secrets, "randbits", return_value=1):
            with self.assertRaisesRegex(MegaError, "Mega D .* timed out"):
                motor.drive(0, 0)
        self.assertEqual([request[0] for request in motor.port.received[-2:]], ["D", "S"])
        self.assertFalse(motor.port.pending)
        self.assertIsNone(motor.confirmed_stop)

    def test_stop_ack_can_arrive_in_parts_with_silence_between_them(self):
        motor = self.make_mega()
        motor.port.read_gaps["S", 2] = 0.010
        motor.stop()
        self.assertEqual(motor.confirmed_stop, (7, 2))

    def test_late_arm_can_confirm_stop_on_independent_budget(self):
        motor = self.make_mega()
        motor.port.newline_delays["A"] = motor.timeout
        motor.port.newline_delays["S"] = 0.0625
        with self.assertRaisesRegex(MegaError, "Mega A .* timed out"):
            motor.arm()
        self.assertIsNone(motor.session)
        self.assertEqual(motor.confirmed_stop, (7, 3))
        self.assertEqual([request[0] for request in motor.port.received],
                         ["S", "A", "S"])

    def test_manual_cancellation_precedes_drive_write_and_allows_stop(self):
        motor = self.make_mega(ManualMega)
        motor.link_current = lambda: True
        motor.arm()
        motor.cancelled = lambda: True
        with self.assertRaisesRegex(MotionCancelled, "Stop pending"):
            motor.drive(10, 20)
        self.assertIsNone(motor.session)
        self.assertEqual(motor.confirmed_stop, (7, 3))
        self.assertEqual([request[0] for request in motor.port.received],
                         ["S", "A", "S"])
