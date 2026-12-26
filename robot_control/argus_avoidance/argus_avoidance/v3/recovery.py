"""Offline V3.6 pilot with earlier search for a stable post-turn exit."""

import math

from .escape import EscapePilot, exit_reserve
from .pilot import Pilot


class RecoveryPilot(EscapePilot):
    """Use the coverage planner normally and rank exits after a failed turn."""

    def extra_probes(self):
        if self.failures:
            return range(-180, 181, 5)
        return super().extra_probes()

    def choose(self, ranked, scan, body, pivot_travel, history):
        if not self.failures:
            return super().choose(ranked, scan, body, pivot_travel, history)

        self.extra_gap = None
        choices = []
        offset = abs(scan.angle_increment)
        bin_degrees = math.degrees(offset)
        projections = {}

        def reserve_at(degrees):
            if degrees not in projections:
                projections[degrees] = exit_reserve(scan, math.radians(degrees), body, pivot_travel)
            return projections[degrees]

        for score, deg in ranked:
            if deg == 0 and self.early:
                score -= 5.
            angle = math.radians(deg)
            gap = reserve_at(deg)
            if gap <= 0:
                continue
            # Prefer exits that retain room when the turn lands a few degrees
            # away from its target. Only the original gap gates this estimate.
            stable_gap = min(gap, reserve_at(deg - bin_degrees), reserve_at(deg + bin_degrees))
            retry = deg != 0 and any(
                abs(math.remainder(self.yaw + angle - yaw, math.tau)) <= math.pi / 8
                for attempt in self.failures for yaw in attempt)
            choices.append((not retry, min(stable_gap, body.margin), score, deg, gap))

        choices.sort(reverse=True)
        tolerance = pivot_travel * math.sin(offset / 2)
        for index, (novel, stable_gap, score, deg, gap) in enumerate(choices):
            result = Pilot.choose(self, [(score, deg)], scan, body, pivot_travel, history)
            if result[0] is None:
                continue
            heading = self.chosen
            # Compare scores within half a bin of the best cleared reserve.
            # A positive neighboring reserve remains preferable to a narrow peak.
            alternatives = [(other_score, other_deg, other_gap)
                            for other_novel, reserve, other_score, other_deg, other_gap
                            in choices[index + 1:]
                            if other_novel == novel and (reserve > 0) == (stable_gap > 0)
                            and stable_gap - reserve <= tolerance
                            and other_score > score]
            for other_score, other_deg, other_gap in sorted(alternatives, reverse=True):
                alternate = Pilot.choose(self, [(other_score, other_deg)], scan,
                                         body, pivot_travel, history)
                if alternate[0] is not None:
                    self.extra_gap = other_gap
                    return alternate
            self.chosen = heading
            self.extra_gap = gap
            return result

        return super().choose(ranked, scan, body, pivot_travel, history)
