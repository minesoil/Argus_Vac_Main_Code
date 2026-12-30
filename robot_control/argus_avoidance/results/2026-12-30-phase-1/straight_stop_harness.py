from dataclasses import dataclass, asdict
from queue import Queue
import hashlib
import json
import threading

from argus_avoidance.v33.straight_run import StraightRun


@dataclass(frozen=True)
class Frame:
    number: int
    kind: str
    epoch: int
    sequence: int
    wheels: tuple


@dataclass(frozen=True)
class Reply:
    request: Frame
    accepted: bool
    authority: int


class Timeline:
    def __init__(self, origin_ms):
        self.origin_ms = origin_ms
        self.ms = 0
        self.host_time_override = None
        self.entries = []

    def clock(self):
        if self.host_time_override is not None:
            return self.host_time_override
        return (self.origin_ms + self.ms) / 1000

    def record(self, actor, event, frame=None, **details):
        # In CPython list.append does not wait on any study lock. For a commit
        # this single append IS insertion of the immutable frame in the link.
        self.entries.append((self.ms, actor, event, frame, details))

    def rows(self):
        return [
            dict(order=order, ms=ms, origin_ms=self.origin_ms, actor=actor,
                 event=event, frame=asdict(frame) if frame else None, **details)
            for order, (ms, actor, event, frame, details) in enumerate(self.entries, 1)
        ]


class Pause:
    def __init__(self, kind=None, stage=None):
        self.kind, self.stage = kind, stage
        self.arrived = threading.Event()
        self.release = threading.Event()

    def at(self, kind, stage):
        if (kind, stage) == (self.kind, self.stage):
            self.arrived.set()
            if not self.release.wait(5):
                raise AssertionError("study pause was not released")


class OfferWithdrawn(PermissionError):
    """A deliberate fake-channel cancellation at the insertion boundary."""


class StopConfirmationRequired(TimeoutError):
    """The offline Stop call returned without a matching success reply."""


class Link:
    """In-memory receiver model with an independently stepped integer clock."""

    def __init__(self, timeline, pause):
        self.trace, self.pause = timeline, pause
        self.wheels = (0, 0)
        self.epoch = 1
        self.sequence = 0
        self.expiry = None
        self.frame_count = 0
        self.drive_count = 0
        self.sender_epoch = 1
        self.stop_losses = 0
        self.reply_losses = set()
        self.delivered = {}
        self.awaiting = {}
        self.reply_injection = {}

    def clock_step(self, ms, host_seconds):
        """Baseline link uses the test clock directly."""


    def _clear(self):
        self.wheels = (0, 0)
        self.expiry = None
        self.sequence = 0
        self.epoch += 1

    def advance(self):
        if self.expiry is not None and self.trace.ms >= self.expiry:
            deadline = self.expiry
            self._clear()
            self.record_receiver("expiry", deadline=deadline)

    def record_receiver(self, event, frame=None, **details):
        self.trace.record("receiver", event, frame, wheels=self.wheels,
                          authority=self.epoch, expiry_ms=self.expiry, **details)

    def deliver(self, frame):
        # The study scheduler never calls deliver concurrently with delivery
        # by the paused sender. An already delivered frame yields the same reply.
        if frame.number not in self.delivered:
            if frame.kind == "stop" and self.stop_losses:
                self.stop_losses -= 1
                self.trace.record("link", "request_lost", frame)
                self.delivered[frame.number] = None
                return None
            self.advance()
            self.record_receiver("arrival", frame)
            accepted = False
            if frame.kind == "stop":
                self._clear()
                accepted = True
            elif frame.kind == "arm":
                if frame.epoch == self.epoch and self.expiry is None:
                    self.expiry = self.trace.ms + 350
                    accepted = True
                else:
                    self._clear()
            elif (frame.epoch == self.epoch and self.expiry is not None
                  and frame.sequence == self.sequence + 1):
                self.wheels = frame.wheels
                self.sequence = frame.sequence
                self.expiry = self.trace.ms + 350
                accepted = True
            else:
                self._clear()
            self.record_receiver("accepted" if accepted else "rejected", frame)
            self.delivered[frame.number] = Reply(frame, accepted, self.epoch)
            if accepted:
                self.record_receiver("reply_emitted", frame, accepted=True)
            else:
                # The real protocol is silent on rejection. Expose a separate
                # fixture-only refusal to isolate expiry from missing ACK cases.
                self.trace.record("fixture", "synthetic_refusal", frame)
        return self.delivered[frame.number]

    def commit(self, frame):
        self.pause.at(frame.kind, "at_offer")
        self.trace.record("link", "committed", frame)
        self.pause.at(frame.kind, "offer_inserted")

    def present_reply(self, reply):
        frame = reply.request
        awaiting = self.awaiting.get(frame.number)
        if awaiting != frame:
            event = "mismatched_reply_discarded" if self.awaiting else "orphan_reply_discarded"
            self.trace.record("link", event, frame, supplied=asdict(reply),
                              sender_epoch=self.sender_epoch,
                              awaiting=[asdict(item) for item in self.awaiting.values()])
            return False
        if not reply.accepted:
            self.trace.record("host", "synthetic_refusal_observed", frame)
            return False
        sensible_authority = (
            type(reply.authority) is int and 1 <= reply.authority <= 0xffffffff
            and (reply.authority > frame.epoch if frame.kind == "stop"
                 else reply.authority == frame.epoch)
        )
        if not sensible_authority:
            self.trace.record("host", "reply_authority_rejected", frame,
                              supplied=asdict(reply), sender_epoch=self.sender_epoch)
            return False
        self.sender_epoch = reply.authority
        self.trace.record("host", "reply", frame, accepted=True)
        return True

    def exchange(self, kind, wheels=(0, 0), sequence=0):
        self.frame_count += 1
        frame = Frame(self.frame_count, kind, self.sender_epoch, sequence, wheels)
        self.trace.record("host", "intent", frame)
        self.pause.at(kind, "before_commit")
        self.awaiting[frame.number] = frame
        try:
            self.commit(frame)
            self.pause.at(kind, "after_commit")
            reply = self.deliver(frame)
            self.pause.at(kind, "waiting_reply")
            for injected in self.reply_injection.get(kind, ()):
                if self.present_reply(injected):
                    raise AssertionError("wrong-exchange reply reached a current request")
            if kind in self.reply_losses and reply is not None:
                self.trace.record("link", "reply_withheld", frame)
            if reply is None or kind in self.reply_losses:
                self.trace.record("host", "reply_missing", frame)
                raise TimeoutError(f"injected missing {kind} reply")
            if not self.present_reply(reply):
                raise PermissionError(f"injected receiver rejection of {kind}")
        finally:
            del self.awaiting[frame.number]

    def arm(self):
        self.exchange("arm")

    def drive(self, left, right):
        self.drive_count += 1
        kind = "first_drive" if self.drive_count == 1 else "renewal"
        self.exchange(kind, (left, right), self.drive_count)

    def stop(self):
        self.exchange("stop")


def scan(sequence, age=105, hit=3., delta=0.):
    return dict(sequence=sequence, age_ms=age, front=7.5,
                points=[(angle, 3. + delta, 1) for angle in range(360)]
                + [(0, hit, 1)])


class ObservedRun(StraightRun):
    def stop(self, reason="operator_stop"):
        if reason != "operator_stop":
            return super().stop(reason)
        self.study.trace.record("operator", "stop_invoked")
        self.study.stop_noticed.set()
        with self._lock:
            self.study.trace.record("host", "stop_lock_acquired")
            super().stop(reason)


class Study:
    def __init__(self, origin_ms=0, pause=None, link_type=Link):
        self.trace = Timeline(origin_ms)
        self.pause = pause if pause is not None else Pause()
        self.run = ObservedRun(clock=self.trace.clock)
        self.run.study = self
        self.link = link_type(self.trace, self.pause)
        self.link.run = self.run
        self.run._motor = self.run._control.motor = self.link
        self.threads = []
        self.errors = Queue()
        self.stop_noticed = threading.Event()
        self.watch_release = threading.Event()

    def __enter__(self):
        self.run.readiness(True, self.trace.clock())
        self.run.start()
        return self

    def __exit__(self, exc_type, exc, tb):
        self.watch_release.set()
        self.pause.release.set()
        for worker in self.threads:
            worker.join(5)
        if any(worker.is_alive() for worker in self.threads):
            raise AssertionError("study did not clean up all workers")
        try:
            # Cleanup isn't an operator Stop from this scenario.
            StraightRun.stop(self.run)
        finally:
            if self.run._worker is not None:
                self.join(self.run._worker)
        if exc_type is None:
            self.check_workers()

    def spawn(self, target, *args, **kwargs):
        def work():
            try:
                target(*args, **kwargs)
            except BaseException as error:
                self.errors.put(error)

        worker = threading.Thread(target=work, name="phase-1-study", daemon=True)
        self.threads.append(worker)
        worker.start()
        return worker

    def check_workers(self):
        if not self.errors.empty():
            raise self.errors.get()

    def join(self, worker):
        worker.join(5)
        if worker.is_alive():
            raise AssertionError("study worker did not finish")

    def move_clock(self, ms, *, host_seconds=None):
        if ms < self.trace.ms:
            raise AssertionError("study clock must be monotonic")
        effective_time = ((self.trace.origin_ms + ms) / 1000
                          if host_seconds is None else host_seconds)
        self.link.clock_step(ms, effective_time)
        self.trace.host_time_override = host_seconds
        self.trace.ms = ms
        self.link.advance()

    def feed(self, sequence, packet=None, truth="fresh", *, refresh=True):
        if refresh:
            self.run.readiness(True, self.trace.clock())
        packet = scan(sequence) if packet is None else packet
        encoded = json.dumps(packet, sort_keys=True).encode("utf-8")
        ranges = json.dumps(packet.get("points") if isinstance(packet, dict)
                            else None).encode("utf-8")
        self.trace.record("input", "scan", sequence=sequence, truth=truth,
                          packet_sha256=hashlib.sha256(encoded).hexdigest(),
                          ranges_sha256=hashlib.sha256(ranges).hexdigest())
        self.run.observe(packet, self.trace.clock() - .01)


    def tick(self, sequence, **kwargs):
        self.move_clock(sequence * 90)
        self.feed(sequence, **kwargs)

    def operator_stop(self):
        self.run.stop()

    def snapshot(self, label):
        control = self.run._control
        self.trace.record("host", "snapshot", label=label, phase=self.run._phase,
                          reason=self.run._reason, fault=control.fault,
                          session_active=control.session is not None,
                          host_wheels=(control.left, control.right),
                          expiry_seconds=control.deadline,
                          run_end_seconds=self.run._end if self.run._end != float("inf") else None)
        self.link.record_receiver("snapshot", label=label)

    def verify_single_use(self):
        try:
            self.run.start()
        except RuntimeError as error:
            if str(error) != "Single use only":
                raise
            self.trace.record("host", "restart_rejected")
        else:
            raise AssertionError("ended StraightRun restarted")


def witness(origin_ms=0, link_type=Link):
    """Stop during first Drive validation-to-enqueue handoff."""
    with Study(origin_ms, Pause("first_drive", "before_commit"), link_type) as study:
        study.tick(1)
        study.tick(2)
        study.move_clock(270)
        send = study.spawn(study.feed, 3)
        if not study.pause.arrived.wait(5):
            raise AssertionError("first drive never reached precommit pause")
        stop = study.spawn(study.operator_stop)
        # Wait for the actual notice, not for a thread scheduled/sent assumption.
        # The separate test-side event is set below by the notice hook.
        if not study.stop_noticed.wait(5):
            raise AssertionError("Stop invocation was not observed")
        study.pause.release.set()
        study.join(send)
        study.join(stop)
        study.check_workers()
        study.snapshot("after Stop")
        study.verify_single_use()
        return study.trace.rows()
