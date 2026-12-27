"""Opt-in V3.7 preference for a clear departure on a recovery landing."""

from ..pivot_v2 import pivot_gap
from .pilot import Pilot
from .recovery import RecoveryPilot


class LandingPilot(RecoveryPilot):
    def __init__(self, width):
        super().__init__(width)
        self._turn_completed = False
        self._prefer_landing_forward = False

    def started(self, now, relative):
        super().started(now, relative)
        self._turn_completed = False

    def completed_turn(self):
        self._turn_completed = True

    def suggest(self, now, sweep, pose, body, angles, pivot_travel, history):
        # The simulator calls suggest during a stationary assessment. Capture
        # the first landing before EscapePilot records its heading.
        self._prefer_landing_forward = (
            self._turn_completed and self.fresh and bool(self.failures)
            and self.pending is not None and self.landing is None)
        return super().suggest(now, sweep, pose, body, angles, pivot_travel, history)

    def choose(self, ranked, scan, body, pivot_travel, history):
        if self._prefer_landing_forward:
            # An unsuccessful preference must not reappear in a same-tick replan.
            self._prefer_landing_forward = False
            forward = next((candidate for candidate in ranked if candidate[1] == 0), None)
            if forward is not None:
                reserve = pivot_gap(scan, body, pivot_travel)
                if reserve > 0:
                    result = Pilot.choose(self, [forward], scan, body, pivot_travel, history)
                    if result[0] == 'forward':
                        self.extra_gap = reserve
                        return result
        return super().choose(ranked, scan, body, pivot_travel, history)
