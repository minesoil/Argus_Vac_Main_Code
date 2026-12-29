"""Exercise C1 timestamp continuity using only synthetic serial bytes."""

from collections import deque
import struct
import unittest

from argus_avoidance.c1 import C1Reader
from argus_avoidance.v33.sweep_export import encode_latest
from argus_avoidance.v33.sweep_shadow import decode_record


class C1ContinuityTests(unittest.TestCase):
    def read_sweeps(self, node_counts):
        revolution = b''.join(
            struct.pack('<BHH', 4 | (1 if index == 0 else 2),
                        1 | (index * 320), 4000)
            for index in range(144)
        )
        chunks = deque(revolution[:5 * count] for count in node_counts)
        decoded = []
        now = 0.

        class FakePort:
            def __init__(self, **kwargs):
                pass

            @property
            def in_waiting(self):
                return len(chunks[0]) if chunks else 0

            def read(self, length):
                nonlocal now
                sweep = reader.latest
                if sweep is not None and (
                    not decoded or decoded[-1].sequence != sweep.sequence
                ):
                    record = encode_latest(sweep, [0., 0., 0.], 'f' * 32, now)
                    decoded.append(decode_record(record).sweep)
                if not chunks:
                    reader.ended.set()
                    return b''
                now += .125
                return chunks.popleft()

        reader = C1Reader('fake', serial_factory=FakePort, clock=lambda: now)
        reader._read()
        self.assertIsNone(reader.error)
        self.assertEqual([sweep.nodes for sweep in decoded], [144, 144])
        return decoded

    def test_intact_revolutions_share_a_wire_timestamp(self):
        first, second = self.read_sweeps([144, 144, 1])
        self.assertEqual(first.finished, second.started)

    def test_short_revolution_leaves_a_gap_between_reported_sweeps(self):
        first, second = self.read_sweeps([144, 65, 144, 1])
        # The reader currently numbers only the revolutions it publishes.
        self.assertEqual(second.sequence, first.sequence + 1)
        self.assertEqual(second.started - first.finished, .125)
