"""Witness for unchanged Phase 1 logic. All I/O is generated and in memory."""

from importlib import import_module
import threading
import unittest


harness = import_module("results.2026-12-30-phase-1.straight_stop_harness")


class TestStraightStopStudy(unittest.TestCase):
    def test_unchanged_first_drive_can_commit_after_stop_invocation(self):
        rows = harness.witness()
        notice = next(row["order"] for row in rows if row["event"] == "stop_invoked")
        acquired = next(row["order"] for row in rows if row["event"] == "stop_lock_acquired")
        first_drive = [row for row in rows if row["frame"]
                       and row["frame"]["kind"] == "first_drive"]
        commit = next(row for row in first_drive if row["event"] == "committed")
        accepted = next(row for row in first_drive if row["event"] == "accepted")
        self.assertEqual(commit["frame"]["wheels"], (10, 10))
        self.assertLess(notice, commit["order"])
        self.assertLess(commit["order"], accepted["order"])
        self.assertLess(accepted["order"], acquired)
        self.assertEqual(rows[-2]["wheels"], (0, 0))
        self.assertEqual(rows[-1]["event"], "restart_rejected")


cases = import_module("results.2026-12-30-phase-1.straight_stop_cases")
candidate = import_module("results.2026-12-30-phase-1.straight_stop_candidate")


def select(rows, event, kind=None):
    return [row for row in rows if row["event"] == event
            and (kind is None or row["frame"] and row["frame"]["kind"] == kind)]


def run_named(name, corrected=False):
    case = next(item for item in (*cases.matrix(), *cases.arbitration_edges(), *cases.commitment_deadlines())
                if item.name == name)
    return cases.run_case(case, candidate.link_for(case) if corrected else None)


class TestPairedStraightStopStudy(unittest.TestCase):
    def test_earliest_offer_is_the_commit_boundary(self):
        before = "arbitration_at_offer"
        unchanged = run_named(before)
        corrected = run_named(before, corrected=True)
        self.assertGreater(select(unchanged, "committed", "renewal")[0]["order"],
                           select(unchanged, "stop_invoked")[0]["order"])
        stop = select(corrected, "stop_invoked")[0]
        self.assertEqual(stop["arbitration"], "stop_marker")
        denied = select(corrected, "offer_rejected", "renewal")[0]
        self.assertGreater(denied["order"], stop["order"])
        self.assertEqual(denied["ms"], stop["ms"])
        self.assertEqual(select(corrected, "committed", "renewal"), [])
        self.assertEqual(select(corrected, "arrival", "renewal"), [])
        self.assertTrue(select(corrected, "intent_withdrawn", "renewal"))
        self.assertTrue(select(corrected, "restart_rejected"))

        after = run_named("arbitration_offer_inserted", corrected=True)
        notice = select(after, "stop_invoked")[0]["order"]
        earlier = select(after, "committed", "renewal")[0]
        self.assertLess(earlier["order"], notice)
        self.assertEqual(earlier["ms"], select(after, "stop_invoked")[0]["ms"])
        self.assertGreater(select(after, "accepted", "renewal")[0]["order"], notice)
        self.assertEqual(select(after, "intent_withdrawn", "renewal"), [])

    def test_candidate_preserves_normal_path(self):
        rows = run_named("normal", corrected=True)
        self.assertEqual([row["ms"] for row in select(rows, "accepted", "first_drive")],
                         [270])
        self.assertEqual([row["ms"] for row in select(rows, "accepted", "renewal")],
                         [360, 450, 540, 630, 720])
        self.assertEqual([row["ms"] for row in select(rows, "accepted", "stop")], [770])
        self.assertTrue(select(rows, "restart_rejected"))

    def test_lost_stop_and_lost_reply_have_different_receiver_outcomes(self):
        for name, active_wheels in (("stop_lost", (10, 10)),
                                    ("stop_reply_lost", (0, 0))):
            with self.subTest(name=name):
                rows = run_named(name, corrected=True)
                snapshots = [row for row in select(rows, "snapshot")
                             if row["label"] == "host before any later reply"]
                host, receiver = snapshots
                self.assertEqual(host["phase"], "fault")
                self.assertIsNotNone(host["fault"])
                self.assertEqual(receiver["wheels"], active_wheels)
                self.assertTrue(select(rows, "arm_rejected_after_reconnect"))
        lost = run_named("stop_lost", corrected=True)
        mismatches = select(lost, "mismatched_reply_discarded", "first_drive")
        self.assertEqual(len(mismatches), 2)
        self.assertTrue(all(row["awaiting"][0]["kind"] == "stop" for row in mismatches))
        self.assertEqual(mismatches[0]["sender_epoch"], mismatches[1]["sender_epoch"])
        self.assertNotEqual(mismatches[1]["supplied"]["authority"],
                            mismatches[1]["sender_epoch"])
        self.assertEqual(select(lost, "reply", "stop"), [])
        late = run_named("late_stop_reply", corrected=True)
        self.assertEqual(len(select(late, "orphan_reply_discarded", "stop")), 2)

    def test_precommitted_renewal_and_expiry_edges(self):
        before = run_named("renewal_before_commit_both_stops_lost", corrected=True)
        after = run_named("renewal_after_commit_both_stops_lost", corrected=True)
        self.assertEqual(len(select(before, "request_lost", "stop")), 2)
        self.assertEqual(len(select(after, "request_lost", "stop")), 2)
        self.assertEqual(select(before, "expiry")[0]["deadline"], 620)
        self.assertEqual(select(after, "expiry")[0]["deadline"], 969)
        for offset in (-1, 0, 1):
            with self.subTest(offset=offset):
                rows = run_named(f"receiver_expiry_0_{offset}", corrected=True)
                if offset < 0:
                    self.assertTrue(select(rows, "accepted", "renewal"))
                else:
                    self.assertTrue(select(rows, "rejected", "renewal"))

    def test_relabeling_witness_preserves_identical_controller_inputs(self):
        fresh = run_named("fresh_stationary", corrected=True)
        copied = run_named("relabeled_exact", corrected=True)
        tiny = run_named("relabeled_tiny", corrected=True)
        def digests(rows):
            return [row["packet_sha256"] for row in select(rows, "scan")]

        self.assertEqual(digests(fresh), digests(copied))
        self.assertNotEqual(digests(fresh), digests(tiny))
        for rows in (fresh, copied, tiny):
            self.assertTrue(select(rows, "accepted", "first_drive"))
            self.assertTrue(select(rows, "accepted", "renewal"))

    def test_worker_cleanup_after_blocked_watchdog(self):
        rows = run_named("guard_stall", corrected=True)
        self.assertLess(select(rows, "lock_unavailable")[0]["order"],
                        select(rows, "expiry")[0]["order"])
        self.assertLess(select(rows, "expiry")[0]["order"],
                        select(rows, "lock_acquired")[0]["order"])
        self.assertFalse(any(worker.name == "phase-1-study" for worker in threading.enumerate()))


    def test_cleanup_releases_both_gates_after_deliberate_assertion(self):
        study = harness.Study(pause=harness.Pause("first_drive", "before_commit"))
        study.run._lock = cases.WatchingLock(study)
        with self.assertRaisesRegex(AssertionError, "^intentional cleanup probe$"):
            with study:
                study.tick(1)
                study.tick(2)
                study.move_clock(270)
                sender = study.spawn(study.feed, 3)
                cases.await_event(study.pause.arrived, "sender barrier during cleanup probe")
                cases.await_event(study.run._lock.gate_entered, "watchdog barrier during cleanup probe")
                self.assertFalse(study.watch_release.is_set())
                self.assertFalse(study.pause.release.is_set())
                raise AssertionError("intentional cleanup probe")
        self.assertFalse(sender.is_alive())
        self.assertFalse(study.run._worker.is_alive())
        self.assertTrue(study.errors.empty())
        self.assertEqual(study.link.wheels, (0, 0))

    def test_deadline_at_commit_preserves_strict_original_limits(self):
        for boundary in ("run_cap", "scan_expiry", "readiness_expiry", "active_lease"):
            for edge in ("below", "at", "above"):
                with self.subTest(boundary=boundary, edge=edge):
                    name = f"commit_{boundary}_{edge}"
                    original = run_named(name)
                    corrected = run_named(name, corrected=True)
                    probe = select(corrected, "held_deadline_probe")[0]
                    intended = select(corrected, "intent", "renewal")[-1]["frame"]
                    original_commits = select(original, "committed", "renewal")
                    self.assertEqual(original_commits[-1]["frame"], intended)
                    if edge == "below":
                        committed = select(corrected, "committed", "renewal")[-1]
                        self.assertEqual(committed["frame"], intended)
                        self.assertLess(committed["host_seconds"], probe["limit_seconds"])
                    else:
                        self.assertNotIn(intended, [row["frame"] for row in select(corrected, "committed")])
                        blocked = select(corrected, "offer_rejected", "renewal")[-1]
                        self.assertEqual(blocked["frame"], intended)
                        self.assertEqual(blocked["block_reason"], boundary)
                        self.assertGreaterEqual(blocked["host_seconds"], probe["limit_seconds"])

    def test_earlier_commit_is_not_retracted_at_run_cap(self):
        rows = run_named("run_cap_after_commit", corrected=True)
        probe = select(rows, "held_deadline_probe")[0]
        committed = select(rows, "committed", "renewal")[-1]
        delivered = select(rows, "accepted", "renewal")[-1]
        self.assertEqual(committed["frame"], delivered["frame"])
        self.assertLess(committed["order"], probe["order"])
        self.assertGreater(delivered["order"], probe["order"])
        self.assertTrue(select(rows, "restart_rejected"))

    def test_silent_stop_failure_requires_matching_success(self):
        original = run_named("silent_stop_loss")
        corrected = run_named("silent_stop_loss", corrected=True)
        self.assertTrue(select(original, "arm_allowed_after_reconnect"))
        self.assertTrue(select(corrected, "missing_ack_hidden"))
        self.assertTrue(select(corrected, "stop_confirmation_missing"))
        self.assertTrue(select(corrected, "arm_rejected_after_reconnect"))
        host, receiver = [row for row in select(corrected, "snapshot")
                          if row["label"] == "host before any later reply"]
        self.assertEqual(host["phase"], "fault")
        self.assertEqual(receiver["wheels"], (10, 10))

    def test_stop_during_arm_drive_and_renewal_reply_wait(self):
        for kind in ("arm", "first_drive", "renewal"):
            with self.subTest(kind=kind):
                rows = run_named(f"{kind}_waiting_reply", corrected=True)
                notice = select(rows, "stop_invoked")[0]["order"]
                self.assertLess(select(rows, "accepted", kind)[0]["order"], notice)
                self.assertGreater(select(rows, "reply", kind)[0]["order"], notice)
                self.assertFalse(any(row["order"] > notice and row["frame"]["kind"] != "stop"
                                     for row in select(rows, "committed")))
                if kind == "arm":
                    self.assertTrue(select(rows, "offer_rejected", "first_drive"))

    def test_prior_successful_stop_reply_cannot_confirm_a_different_stop(self):
        rows = run_named("old_stop_reply_wrong_stop", corrected=True)
        prior = select(rows, "reply", "stop")
        self.assertEqual(len(prior), 1)
        mismatch = select(rows, "mismatched_reply_discarded", "stop")[0]
        self.assertEqual(mismatch["sender_epoch"], mismatch["supplied"]["authority"])
        self.assertEqual(mismatch["frame"], prior[0]["frame"])
        self.assertEqual(mismatch["awaiting"][0]["kind"], "stop")
        self.assertNotEqual(mismatch["frame"]["number"], mismatch["awaiting"][0]["number"])
        self.assertTrue(select(rows, "reply_missing", "stop"))
        self.assertTrue(select(rows, "arm_rejected_after_reconnect"))

    def test_matching_stop_reply_cannot_keep_pre_stop_authority(self):
        trace = harness.Timeline(0)
        link = candidate.CandidateLink(trace, harness.Pause())
        frame = harness.Frame(1, "stop", link.sender_epoch, 0, (0, 0))
        link.awaiting[frame.number] = frame
        forged = harness.Reply(frame, True, frame.epoch)
        self.assertFalse(link.present_reply(forged))
        self.assertEqual(link.sender_epoch, frame.epoch)
        self.assertIsNone(link.confirmed_stop)
        self.assertTrue(select(trace.rows(), "reply_authority_rejected", "stop"))
        self.assertTrue(link.present_reply(harness.Reply(frame, True, frame.epoch + 1)))
        self.assertEqual(link.confirmed_stop, frame)
