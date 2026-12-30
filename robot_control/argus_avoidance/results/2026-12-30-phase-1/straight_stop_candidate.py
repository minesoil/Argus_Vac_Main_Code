"""Offline-only arbitration over the fixture's ordered append-only ledger."""

from importlib import import_module
from math import isfinite
import sys

h = import_module("results.2026-12-30-phase-1.straight_stop_harness")
cases = import_module("results.2026-12-30-phase-1.straight_stop_cases")


class ArbitrationLedger(list):
    """Interpret each frozen offer using only the prefix at insertion.

    Stop, clock transitions and movement use a common append on CPython.
    The fake channel commits an offer at insertion if its prefix permits it.
    Later classification or delivery cannot change that prefix.
    """

    def __init__(self, origin_seconds):
        super().__init__()
        self.origin_seconds = origin_seconds

    def __iter__(self):
        stopped = False
        clock_seconds = self.origin_seconds
        clock_ms = 0
        for ms, actor, event, frame, details in super().__iter__():
            if actor == "operator" and event == "stop_invoked":
                stopped = True
                details = dict(details, arbitration="stop_marker")
            elif event == "arbitration_clock_step":
                clock_seconds = details["host_seconds"]
                ms = clock_ms = details["target_ms"]
            elif event == "movement_offer":
                ms = clock_ms
                expired = [name for name, deadline in details["limits"]
                           if clock_seconds >= deadline]
                reason = "stop_invoked" if stopped else next(iter(expired), None)
                event = "offer_rejected" if reason is not None else "committed"
                details = dict(details, arbitration="ordered_by_insertion",
                               host_seconds=clock_seconds, block_reason=reason)
            yield ms, actor, event, frame, details

    def __reversed__(self):
        return reversed(list(self))


class CandidateLink(h.Link):
    def __init__(self, timeline, pause):
        super().__init__(timeline, pause)
        if sys.implementation.name != "cpython":
            raise RuntimeError("offline arbitration depends on CPython list append")
        if timeline.entries:
            raise ValueError("arbitration ledger must be installed before any event")
        timeline.entries = ArbitrationLedger(timeline.clock())
        self.confirmed_stop = None

    def clock_step(self, ms, host_seconds):
        self.trace.record("clock", "arbitration_clock_step", target_ms=ms,
                          host_seconds=host_seconds)

    def limits(self):
        control = self.run._control
        limits = [
            ("run_cap", self.run._end),
            ("scan_expiry", self.run._expiry),
            ("readiness_expiry", self.run._ready_until),
        ]
        if control.session is not None:
            limits.append(("active_lease", control.deadline))
        return tuple((name, value) for name, value in limits if isfinite(value))

    def present_reply(self, reply):
        accepted = super().present_reply(reply)
        if accepted and reply.request.kind == "stop":
            self.confirmed_stop = reply.request
        return accepted

    def stop(self):
        old_confirmation = self.confirmed_stop
        super().stop()
        if self.confirmed_stop is old_confirmation:
            self.trace.record("host", "stop_confirmation_missing")
            raise h.StopConfirmationRequired("missing matching offline Stop reply")

    def commit(self, frame):
        if frame.kind == "stop":
            return super().commit(frame)
        limits = self.limits()
        self.pause.at(frame.kind, "at_offer")
        self.trace.record("link", "movement_offer", frame, limits=limits)
        self.pause.at(frame.kind, "offer_inserted")
        decision = next(event for _, _, event, item, _ in self.trace.entries if item is frame
                        and event in ("committed", "offer_rejected"))
        if decision == "offer_rejected":
            self.trace.record("host", "intent_withdrawn", frame)
            raise h.OfferWithdrawn("cancelled at offline commitment")


class CandidateSilentLink(CandidateLink, cases.SilentLossLink):
    """Apply the same guard around an adapter that hides Stop timeouts."""


def link_for(case):
    return CandidateSilentLink if case.link_type is cases.SilentLossLink else CandidateLink
