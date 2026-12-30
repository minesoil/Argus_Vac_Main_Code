"""Deterministic schedules for the unchanged straight-run study."""

from dataclasses import asdict, dataclass, replace
from importlib import import_module
import math
import threading

from argus_avoidance.v33.straight_run import StraightRun

h = import_module("results.2026-12-30-phase-1.straight_stop_harness")


def await_event(event, description):
    if not event.wait(5):
        raise AssertionError(f"study did not reach {description}")


def finish_by_watchdog(study):
    await_event(study.run._done, "watchdog terminal state")
    # The flag precedes the stop exchange. Waiting for the lock observes the
    # watchdog's completed transition without making status() check deadlines.
    with study.run._lock:
        study.snapshot("after watchdog")
    study.verify_single_use()


def normal(study):
    if study is None:
        trace = h.Timeline(0)
        trial = StraightRun(clock=trace.clock)
        try:
            trial.readiness(True, trace.clock())
            trial.start()
            for sequence in range(1, 9):
                trace.ms = sequence * 90
                trial.readiness(True, trace.clock())
                trial.observe(h.scan(sequence), trace.clock() - .01)
                trace.record("simulation", "wheels", sequence=sequence,
                             wheels=trial._motor.wheels)
            trace.ms = 770
            await_event(trial._done, "ordinary watchdog terminal state")
            with trial._lock:
                trace.record("simulation", "end", wheels=trial._motor.wheels,
                             reason=trial._reason)
            trace.ms = 900
            trial.observe(h.scan(9), trace.clock() - .01)
            trace.record("simulation", "later", wheels=trial._motor.wheels)
            try:
                trial.start()
            except RuntimeError as error:
                if str(error) != "Single use only":
                    raise
                trace.record("simulation", "restart_rejected")
            return trace.rows()
        finally:
            trial.close()
    for sequence in range(1, 9):
        study.tick(sequence)
        study.snapshot(f"after scan {sequence}")
    study.move_clock(770)
    finish_by_watchdog(study)
    study.tick(10)
    study.snapshot("after further input")


class WatchingLock:
    """Observe a naturally scheduled watchdog entering the held run lock."""

    def __init__(self, study):
        self.lock = study.run._lock
        self.study = study
        self.gate_entered = threading.Event()
        self.waiting = threading.Event()

    def __enter__(self):
        if threading.current_thread() is self.study.run._worker:
            self.gate_entered.set()
            if not self.study.watch_release.wait(5):
                self.study.errors.put(AssertionError("watchdog scheduling gate was not released"))
            if self.lock.acquire(blocking=False):
                return True
            self.study.trace.record("watchdog", "lock_unavailable")
            self.waiting.set()
            result = self.lock.__enter__()
            self.study.trace.record("watchdog", "lock_acquired")
            return result
        return self.lock.__enter__()

    def __exit__(self, *args):
        return self.lock.__exit__(*args)


def interrupt(study, *, scan_number, processing=False, stall=False):
    for sequence in range(1, scan_number):
        study.tick(sequence)
    if processing:
        compare = study.run._replay.compare

        def blocked_compare(*args):
            study.pause.at("scan", "processing")
            return compare(*args)

        study.run._replay.compare = blocked_compare
    study.move_clock(scan_number * 90)
    sender = study.spawn(study.feed, scan_number)
    await_event(study.pause.arrived, "sender barrier")
    if stall:
        study.watch_release.set()
        await_event(study.run._lock.waiting, "blocked watchdog")
        study.move_clock(811)
        study.link.record_receiver("while host watchdog is blocked")
        study.trace.record("host", "guard_pending", done=study.run._done.is_set())
    stop = study.spawn(study.operator_stop)
    await_event(study.stop_noticed, "operator Stop invocation")
    if processing:
        study.join(stop)
    study.pause.release.set()
    study.join(sender)
    study.join(stop)
    if stall:
        check_worker_fault(study, PermissionError, "injected receiver rejection of renewal",
                           optional=True)
    else:
        check_worker_fault(study, h.OfferWithdrawn, "cancelled at offline commitment",
                           optional=True)
    study.check_workers()
    if stall:
        study.join(study.run._worker)
    study.snapshot("after interruption")
    study.move_clock(max(study.trace.ms, scan_number * 90) + 90)
    study.feed(scan_number + 1)
    study.snapshot("later scan")
    study.verify_single_use()


def quality(study, kind):
    if kind in ("fresh_stationary", "relabeled_exact", "relabeled_tiny"):
        original = h.scan(1)
        frozen_ranges = tuple(original["points"])
        for sequence in range(1, 5):
            if sequence == 1 or kind == "fresh_stationary":
                study.tick(sequence, packet=h.scan(sequence), truth="fresh")
                continue
            packet = dict(original, sequence=sequence, age_ms=105)
            packet["points"] = list(frozen_ranges)
            if kind == "relabeled_tiny":
                packet["points"] = [(angle, radius + sequence * .00001, quality)
                                    for angle, radius, quality in packet["points"]]
            study.tick(sequence, packet=packet, truth=kind)
        study.snapshot("after samples")
        return
    if kind == "hazard_before":
        study.tick(1)
        study.tick(2, packet=h.scan(2, hit=.25))
        study.tick(3)
        study.snapshot("after hazard")
        return
    for sequence in range(1, 4):
        study.tick(sequence)
    if kind == "missing":
        study.move_clock(460)
        finish_by_watchdog(study)
        return
    if kind == "simultaneous_loss":
        with study.run._lock:
            study.move_clock(455)
            study.trace.record("input", "readiness_lost_and_scan_missing")
            study.run.readiness(False, study.trace.clock())
        study.snapshot("after simultaneous loss")
        study.verify_single_use()
        return
    study.move_clock(360)
    if kind == "readiness_loss":
        study.run.readiness(False, study.trace.clock())
    else:
        packet = h.scan(4)
        if kind == "hazard_during":
            packet = h.scan(4, hit=.25)
        elif kind == "repeated":
            packet = h.scan(3)
        elif kind == "skipped":
            packet = h.scan(5)
        elif kind == "stale":
            packet = h.scan(4, age=300)
        elif kind == "malformed":
            packet = []
        elif kind == "incomplete":
            packet["points"] = [p for p in packet["points"] if not 180 <= p[0] < 185]
        study.feed(4, packet=packet)
    study.snapshot("after bad input")
    study.verify_single_use()


def deadline(study, kind, offset):
    if kind in ("run_cap", "scan_expiry"):
        scan_count = 8 if kind == "run_cap" else 3
        for sequence in range(1, scan_count + 1):
            study.tick(sequence)
        nominal_ms = 770 if kind == "run_cap" else 455
        host_limit = study.run._end if kind == "run_cap" else study.run._expiry
    else:
        # Preserve readiness while withholding scans so the 2 s cap is tested.
        for ms in range(250, 2000, 250):
            study.move_clock(ms)
            study.run.readiness(True, study.trace.clock())
        nominal_ms = 2000
        host_limit = study.run._end
    with study.run._lock:
        receiver_ms = nominal_ms + offset
        nominal_clock = (study.trace.origin_ms + receiver_ms) / 1000
        precise = None
        if kind == "scan_expiry":
            # Exact source-float boundary, separate from the receiver ms tick.
            direction = -math.inf if offset < 0 else math.inf
            precise = math.nextafter(host_limit, direction) if offset else host_limit
        study.move_clock(receiver_ms, host_seconds=precise)
        study.trace.record("clock", "deadline_probe", boundary=kind,
                           nominal_clock_seconds=nominal_clock,
                           clock_label="adjacent source float" if kind == "scan_expiry" else "nominal integer ms",
                           clock_seconds=study.trace.clock(), host_limit=host_limit,
                           offset_ms=offset, reaches_host_limit=study.trace.clock() >= host_limit)
    if study.trace.clock() >= host_limit:
        finish_by_watchdog(study)
    else:
        with study.run._lock:
            study.snapshot("before host deadline")


class SilentLossLink(h.Link):
    """An adapter that violates the raise-on-missing-ack contract."""

    def stop(self):
        try:
            super().stop()
        except TimeoutError as error:
            if str(error) != "injected missing stop reply":
                raise
            self.trace.record("adapter", "missing_ack_hidden")


def only_injected_timeout(action, kind):
    try:
        action()
    except TimeoutError as error:
        if str(error) != f"injected missing {kind} reply":
            raise
    else:
        raise AssertionError(f"expected injected {kind} timeout")


def losses(study, kind):
    if kind == "old_stop_reply_wrong_stop":
        study.trace.record("fixture", "earlier_stop_preflight")
        study.link.stop()
        previous_stop = study.link.delivered[study.link.frame_count]
        study.link.reply_injection["stop"] = (previous_stop,)
    for sequence in range(1, 4):
        study.tick(sequence)
    if kind in ("stop_lost", "drive_reply_both_stops_lost", "silent_stop_loss",
                "old_stop_reply_wrong_stop"):
        study.link.stop_losses = 2 if "both" in kind else 1
    if kind in ("stop_reply_lost", "late_stop_reply"):
        study.link.reply_losses.add("stop")
    if kind == "stop_lost":
        previous = study.link.delivered[study.link.frame_count]
        stale_epoch = replace(previous, authority=previous.authority - 1)
        # An exact duplicate and a stale-epoch probe during the pending Stop.
        study.link.reply_injection["stop"] = (previous, stale_epoch)
    study.move_clock(360)
    if kind == "drive_reply_both_stops_lost":
        study.link.reply_losses.add("renewal")
        only_injected_timeout(lambda: study.feed(4), "stop")
    elif kind == "silent_stop_loss":
        try:
            study.operator_stop()
        except h.StopConfirmationRequired as error:
            study.trace.record("host", "expected_stop_confirmation_fault", error=str(error))
    else:
        only_injected_timeout(study.operator_stop, "stop")
    study.snapshot("host before any later reply")
    original = next(frame for _, _, event, frame, _ in reversed(study.trace.entries)
                    if event == "committed" and frame.kind == "stop")
    if kind == "late_stop_reply":
        study.move_clock(400)
        reply = study.link.delivered[original.number]
        for event in ("late_reply", "duplicate_reply"):
            study.trace.record("link", event, original, supplied=asdict(reply))
            if study.link.present_reply(reply):
                raise AssertionError("late reply reached a closed exchange")
        study.snapshot("after late and duplicate reply")
    study.move_clock(800)
    study.link.record_receiver("reconnect", session_reset=False)
    last_drive = next(frame for _, _, event, frame, _ in reversed(study.trace.entries)
                      if event == "committed" and frame.kind in ("first_drive", "renewal"))
    stale = replace(last_drive, number=10_001)
    study.trace.record("fixture", "stale_frame_injected", stale)
    study.link.deliver(stale)
    # Restore availability and synchronize receiver identity while preserving
    # the existing host fault and terminal StraightRun.
    study.link.reply_losses.clear()
    study.link.stop_losses = 0
    study.link.sender_epoch = study.link.epoch
    study.trace.record("link", "receiver_identity_sync", authority=study.link.epoch)
    try:
        study.run._control.request("/auto/arm", {"epoch": study.run._control.epoch})
    except h.OfferWithdrawn:
        study.trace.record("host", "rearm_offer_withdrawn_after_reconnect")
    except PermissionError as error:
        if str(error) == "Expired or disabled" and study.run._control.fault:
            study.trace.record("host", "arm_rejected_after_reconnect", error=str(error))
        elif str(error) == "injected receiver rejection of arm":
            study.trace.record("host", "receiver_refused_rearm", error=str(error))
        else:
            raise
    else:
        study.trace.record("host", "arm_allowed_after_reconnect")
        # This is a direct Control probe, never a new StraightRun authorization.
        study.run._control._stop("end isolated probe")
    study.verify_single_use()
    study.snapshot("after reconnect probe")


def check_worker_fault(study, expected_type, message, *, optional=False):
    if study.errors.empty():
        if optional:
            return
        raise AssertionError(f"missing expected worker exception: {message}")
    error = study.errors.get()
    if type(error) is not expected_type or str(error) != message:
        raise error
    study.trace.record("host", "expected_worker_fault", error=str(error))


def disappearing_stops(study, *, precommitted):
    for sequence in range(1, 4):
        study.tick(sequence)
    study.move_clock(360)
    study.link.reply_losses.add("renewal")
    study.link.stop_losses = 2
    sender = study.spawn(study.feed, 4)
    await_event(study.pause.arrived, "renewal with lost reply")
    study.move_clock(370)
    stop = study.spawn(study.operator_stop)
    await_event(study.stop_noticed, "Stop before lost messages")
    study.move_clock(619)
    if precommitted:
        pending = next(frame for _, _, event, frame, _ in reversed(study.trace.entries)
                       if event == "committed" and frame.kind == "renewal")
        study.link.deliver(pending)
    study.pause.release.set()
    study.join(sender)
    study.join(stop)
    check_worker_fault(study, TimeoutError, "injected missing stop reply", optional=True)
    study.check_workers()
    study.snapshot("both Stops lost")
    for ms in (620, 968, 969):
        study.move_clock(ms)
        study.snapshot(f"receiver at {ms} ms")
    study.verify_single_use()


def outstanding(study, offset, relative_to):
    for sequence in range(1, 4):
        study.tick(sequence)
    study.move_clock(360)
    sender = study.spawn(study.feed, 4)
    await_event(study.pause.arrived, "renewal already committed")
    pending = next(frame for _, _, event, frame, _ in reversed(study.trace.entries)
                   if event == "committed" and frame.kind == "renewal")
    stop = study.spawn(study.operator_stop)
    await_event(study.stop_noticed, "Stop before receiver arrival")
    old_expiry = study.link.expiry
    if relative_to == "after_receiver_stop":
        # The host Stop is still waiting for the command lock. This injected
        # Stop is an independent receiver stimulus, labeled in the replay.
        stop_frame = h.Frame(10_000, "stop", study.link.epoch, 0, (0, 0))
        study.trace.record("fixture", "independent_receiver_stop", stop_frame)
        study.link.deliver(stop_frame)
        study.move_clock(361)
    else:
        study.move_clock(old_expiry + offset)
    study.link.deliver(pending)
    study.link.record_receiver("after older arrival", original_expiry_ms=old_expiry)
    study.pause.release.set()
    study.join(sender)
    study.join(stop)
    # A board rejection is an expected injected observation.
    check_worker_fault(study, PermissionError, "injected receiver rejection of renewal",
                       optional=True)
    study.check_workers()
    study.snapshot("after host settles")
    study.verify_single_use()


def arrival_before_stop(study):
    for sequence in range(1, 5):
        study.tick(sequence)
    study.operator_stop()
    study.snapshot("after arrival then Stop")
    study.verify_single_use()


@dataclass(frozen=True)
class Case:
    name: str
    expected: str
    schedule: object
    pause_kind: str = ""
    pause_stage: str = ""
    origin_ms: int = 0
    link_type: type = h.Link
    watch_lock: bool = False


def matrix():
    yield Case("normal_plain", "Forward on scan 3 and zero at the 500 ms cap. Restart is blocked.",
               lambda _: normal(None))
    yield Case("normal", "Forward on scan 3 and zero at the 500 ms cap. Restart is blocked.", normal)
    for name, number in (("first", 3), ("renewal", 4)):
        yield Case(f"scan_processing_{name}", "No new commit after Stop during comparison.",
                   lambda study, number=number: interrupt(study, scan_number=number, processing=True),
                   "scan", "processing")
    for stage in ("before_commit", "after_commit"):
        yield Case(f"renewal_{stage}_both_stops_lost",
                   "No commitment after Stop invocation. Count earlier arrival and expiry.",
                   lambda study, pre=stage == "after_commit": disappearing_stops(study, precommitted=pre),
                   "renewal", stage)
    for kind, scan_number in (("arm", 3), ("first_drive", 3), ("renewal", 4)):
        for stage in ("before_commit", "after_commit", "waiting_reply"):
            yield Case(f"{kind}_{stage}", "No new arm, drive or renewal commit after invocation.",
                       lambda study, number=scan_number: interrupt(study, scan_number=number),
                       kind, stage)
    yield Case("guard_stall", "Receiver expires even while the host watchdog waits.",
               lambda study: interrupt(study, scan_number=4, stall=True),
               "renewal", "after_commit", watch_lock=True)
    for kind in ("hazard_before", "hazard_during", "missing", "repeated", "skipped",
                 "stale", "malformed", "incomplete", "readiness_loss", "simultaneous_loss",
                 "fresh_stationary", "relabeled_exact", "relabeled_tiny"):
        expectation = "Forward on the third genuinely fresh stationary scan." if kind == "fresh_stationary" else (
            "Unknown acquisition freshness must not authorize forward." if kind.startswith("relabeled")
            else "No new forward intent after invalid input or loss.")
        yield Case(kind, expectation, lambda study, name=kind: quality(study, name))
    for kind in ("stop_lost", "stop_reply_lost", "drive_reply_both_stops_lost",
                 "late_stop_reply", "silent_stop_loss", "old_stop_reply_wrong_stop"):
        yield Case(kind, "Missing acknowledgement locks visible host fault independently of receiver.",
                   lambda study, name=kind: losses(study, name),
                   link_type=SilentLossLink if kind == "silent_stop_loss" else h.Link)
    yield Case("arrival_before_stop", "The receiver accepts the earlier arrival and then revokes it on Stop.",
               arrival_before_stop)
    yield Case("arrival_after_receiver_stop", "Reject old epoch after receiver Stop.",
               lambda study: outstanding(study, 0, "after_receiver_stop"),
               "renewal", "after_commit")
    for origin in (0, 1000, 1_000_000_000):
        for offset in (-1, 0, 1):
            for kind in ("run_cap", "scan_expiry", "overall_cap"):
                yield Case(f"{kind}_{origin}_{offset}", "Reject at or after nominal deadline.",
                           lambda study, name=kind, edge=offset: deadline(study, name, edge),
                           origin_ms=origin)
            yield Case(f"receiver_expiry_{origin}_{offset}",
                       "The receiver can accept an earlier renewal below expiry and rejects it at or above the limit.",
                       lambda study, edge=offset: outstanding(study, edge, "expiry"),
                       "renewal", "after_commit", origin_ms=origin)


def held_deadline(study, kind, edge, *, already_committed=False):
    seq = 8 if kind == "run_cap" else 4
    for number in range(1, seq):
        study.tick(number)
    study.pause.kind = "renewal"
    study.pause.stage = "offer_inserted" if already_committed else "at_offer"
    study.move_clock(seq * 90)
    packet = h.scan(seq, age=10) if kind in ("readiness_expiry", "active_lease") else h.scan(seq)
    sender = study.spawn(study.feed, seq, packet, refresh=kind != "readiness_expiry")
    await_event(study.pause.arrived, "deadline handoff pause")
    run = study.run
    limit = {
        "run_cap": run._end,
        "scan_expiry": run._expiry,
        "readiness_expiry": run._ready_until,
        "active_lease": run._control.deadline,
    }[kind]
    direction = -math.inf if edge < 0 else math.inf
    source_clock = math.nextafter(limit, direction) if edge else limit
    nominal_ms = round(limit * 1000 - study.trace.origin_ms)
    if kind == "active_lease" and edge < 0:
        # The independent receiver may still be on its final pre-expiry tick.
        nominal_ms -= 1
    study.move_clock(nominal_ms, host_seconds=source_clock)
    study.trace.record("clock", "held_deadline_probe", boundary=kind, edge=edge,
                       host_seconds=source_clock, limit_seconds=limit,
                       clock_label="exact source limit or adjacent float",
                       receiver_clock_label="independent nominal receiver boundary tick")
    study.pause.release.set()
    study.join(sender)
    outcomes = [(h.OfferWithdrawn, "cancelled at offline commitment")]
    if kind == "active_lease" and edge >= 0:
        outcomes.append((PermissionError, "injected receiver rejection of renewal"))
    if not study.errors.empty():
        error = study.errors.get()
        if (type(error), str(error)) not in outcomes:
            raise error
        study.trace.record("host", "expected_worker_fault", error=str(error))
    study.check_workers()
    study.snapshot("after releasing deadline handoff")
    if study.run._done.is_set():
        study.verify_single_use()


def commitment_deadlines():
    boundaries = ("run_cap", "scan_expiry", "readiness_expiry", "active_lease")
    for kind in boundaries:
        for label, edge in (("below", -1), ("at", 0), ("above", 1)):
            yield Case(f"commit_{kind}_{label}",
                       "Commit before the earliest source limit and withdraw at or after it.",
                       lambda study, name=kind, edge=edge: held_deadline(study, name, edge))
    yield Case("run_cap_after_commit", "Earlier commitment can arrive after the run cap.",
               lambda study: held_deadline(study, "run_cap", 1, already_committed=True))


def arbitration_edges():
    for stage in ("at_offer", "offer_inserted"):
        yield Case(f"arbitration_{stage}",
                   "Before insertion withdraw. After insertion preserve the committed request.",
                   lambda study: interrupt(study, scan_number=4), "renewal", stage)


def run_case(case, link_type=None):
    if case.name == "normal_plain":
        rows = case.schedule(None)
    else:
        study = h.Study(case.origin_ms, h.Pause(case.pause_kind, case.pause_stage),
                        case.link_type if link_type is None else link_type)
        if case.watch_lock:
            study.run._lock = WatchingLock(study)
        with study:
            case.schedule(study)
            rows = study.trace.rows()
    return [dict(case=case.name, expected=case.expected, **row) for row in rows]
