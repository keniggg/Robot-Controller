"""Synthetic Ubuntu monotonic evidence for the isolated V1.2 observer."""

from hashlib import sha256
import unittest

from .evidence import EventBuffer, evaluate


SECOND = 1_000_000_000
MILLISECOND = 1_000_000
FRAME_DEADLINE = 2 * SECOND
LAUNCH = 10 * SECOND
READY = 11_600 * MILLISECOND
FIRST_DUE = 12_990 * MILLISECOND
FIRST_CAPTURE = 13 * SECOND
FIRST_STATE_READY = 13_030 * MILLISECOND
FIRST_FRAME = 17
T0 = 13_200 * MILLISECOND
WINDOW_END = T0 + 60 * SECOND
EPOCH = 100 * SECOND


class ObservationFixtures(unittest.TestCase):
    def record(self, buffer, kind, at_ns, **fields):
        self.assertTrue(
            buffer.record(kind, at_ns, session_id="render", run_id="run", cycle=0, **fields),
            kind,
        )

    def identity(self, frame_index, source_ns):
        return {
            "frame_index": frame_index,
            "sequence": 11 * frame_index + 3,
            "stamp_ns": EPOCH + source_ns,
            "state_sha256": sha256(str(frame_index).encode("ascii")).hexdigest(),
        }

    def source_step(self, slot_index):
        # Sample the first 2 ms step at or after the slot on a 15 Hz source clock.
        step_ns = 2 * MILLISECOND
        step = (slot_index * SECOND + 15 * step_ns - 1) // (15 * step_ns)
        return step, step * step_ns

    def due(self, buffer, slot_index, at_ns):
        step, source_ns = self.source_step(slot_index)
        self.record(buffer, "step", at_ns, step=step, source_ns=source_ns)
        self.record(
            buffer, "due", at_ns, slot_index=slot_index, step=step, source_ns=source_ns
        )

    def ready_run(self, *, first_step_ns=12 * SECOND):
        buffer = EventBuffer(128)
        self.record(buffer, "launch", LAUNCH)
        identity = self.identity(0, 0)
        capture_ns = LAUNCH + 100 * MILLISECOND
        state_ns = capture_ns + 10 * MILLISECOND
        self.record(
            buffer, "state_ready", state_ns, capture_ns=capture_ns,
            deadline_ns=capture_ns + 120 * SECOND, **identity
        )
        self.record(buffer, "published", state_ns + 1, **identity)
        self.complete(buffer, identity, LAUNCH + 200 * MILLISECOND)
        if first_step_ns < READY:
            self.record(buffer, "step", first_step_ns, step=1, source_ns=2 * MILLISECOND)
        for offset, component in enumerate(("graph", "recording", "cuda", "r5", "release")):
            self.record(buffer, "ready_check", READY - 5 + offset, component=component, ok=True)
        self.record(buffer, "ready", READY)
        if first_step_ns >= READY:
            self.record(buffer, "step", first_step_ns, step=1, source_ns=2 * MILLISECOND)
        self.due(buffer, 1, FIRST_DUE)
        return buffer

    def publish(self, buffer, slot_index, frame_index, capture_ns, state_ready_ns):
        step, source_ns = self.source_step(slot_index)
        identity = self.identity(frame_index, source_ns)
        self.record(buffer, "bind", capture_ns, slot_index=slot_index, step=step, **identity)
        self.record(
            buffer, "state_ready", state_ready_ns, capture_ns=capture_ns,
            deadline_ns=capture_ns + FRAME_DEADLINE, **identity
        )
        self.record(buffer, "published", state_ready_ns + 1, **identity)
        return identity

    def complete(self, buffer, identity, at_ns):
        self.record(buffer, "returned", at_ns - 1, **identity)
        self.record(buffer, "validated", at_ns, pixels_sha256="a" * 64, **identity)

    def first_publication(self, buffer):
        return self.publish(buffer, 1, FIRST_FRAME, FIRST_CAPTURE, FIRST_STATE_READY)

    def anchored_run(self):
        buffer = self.ready_run()
        self.complete(buffer, self.first_publication(buffer), T0)
        return buffer

    def finish(self, buffer, last_slot, at_ns=WINDOW_END + FRAME_DEADLINE):
        self.record(buffer, "end", at_ns, last_slot=last_slot)
        return evaluate(buffer)

    def test_first_real_slot_anchors_on_ubuntu_validation(self):
        buffer = self.ready_run()
        first = self.first_publication(buffer)
        self.complete(buffer, first, T0)
        self.record(buffer, "ack", T0 + SECOND, **first)
        result = self.finish(buffer, 1)

        self.assertEqual(result["t0_ns"], T0)
        self.assertEqual(result["anchor_frame"], FIRST_FRAME)
        self.assertEqual(result["window_end_ns"], WINDOW_END)
        self.assertEqual(result["launch_to_ready_ns"], READY - LAUNCH)
        self.assertEqual(result["ready_to_anchor_ns"], T0 - READY)
        self.assertEqual(result["delivery_frames"], [])
        self.assertEqual(result["latency_samples"], [])

    def test_first_physical_step_before_readiness_prevents_anchor(self):
        buffer = self.ready_run(first_step_ns=READY - MILLISECOND)
        self.complete(buffer, self.first_publication(buffer), T0)
        result = self.finish(buffer, 1)

        self.assertIsNone(result["t0_ns"])
        self.assertEqual(result["status"], "failed")

    def test_ack_alone_does_not_anchor(self):
        buffer = self.ready_run()
        first = self.first_publication(buffer)
        self.record(buffer, "returned", T0 - 1, **first)
        self.record(buffer, "ack", T0, **first)
        result = self.finish(buffer, 1)

        self.assertIsNone(result["t0_ns"])
        self.assertEqual(result["delivery_frames"], [])
        self.assertEqual(result["latency_samples"], [])

    def test_first_deadline_uses_original_capture_and_never_reanchors(self):
        deadline_ns = FIRST_CAPTURE + FRAME_DEADLINE
        for offset_ns in (-1, 0, 1):
            with self.subTest(offset_ns=offset_ns):
                buffer = self.ready_run()
                self.complete(buffer, self.first_publication(buffer), deadline_ns + offset_ns)
                next_capture_ns = deadline_ns + 100 * MILLISECOND
                self.due(buffer, 2, next_capture_ns)
                second = self.publish(buffer, 2, 18, next_capture_ns, next_capture_ns)
                self.complete(buffer, second, next_capture_ns + MILLISECOND)
                result = self.finish(buffer, 2, deadline_ns + 62 * SECOND)

                if offset_ns < 0:
                    self.assertEqual(result["t0_ns"], deadline_ns - 1)
                    self.assertEqual(result["delivery_frames"], [18])
                else:
                    self.assertEqual(result["status"], "failed")
                    self.assertIsNone(result["t0_ns"])
                    self.assertTrue(result["anchor_failure"])
                    self.assertEqual(result["delivery_frames"], [])

    def test_first_slot_requires_matching_state_identity(self):
        buffer = self.ready_run()
        first = self.first_publication(buffer)
        self.record(buffer, "returned", T0 - 1, **first)
        first["state_sha256"] = "b" * 64
        self.record(buffer, "validated", T0, pixels_sha256="a" * 64, **first)
        result = self.finish(buffer, 1)

        self.assertIsNone(result["t0_ns"])
        self.assertIn(result["status"], ("failed", "insufficient_evidence"))

    def test_stall_does_not_synthesize_future_source_opportunities(self):
        result = self.finish(self.anchored_run(), 1)

        self.assertEqual(result["t0_ns"], T0)
        self.assertEqual(result["expected_slots"], [])
        self.assertEqual(result["delivery_frames"], [])

    def test_reached_but_unpublished_slots_stay_in_denominator(self):
        buffer = self.ready_run()
        first = self.first_publication(buffer)
        self.due(buffer, 2, T0 - 10 * MILLISECOND)
        self.record(buffer, "unpublished", T0 - 1, slot_index=2, reason="previous_frame_busy")
        self.complete(buffer, first, T0)
        self.due(buffer, 3, T0 + SECOND)
        self.record(
            buffer, "unpublished", T0 + SECOND + 1, slot_index=3, reason="previous_frame_busy"
        )
        result = self.finish(buffer, 3)

        self.assertEqual(result["status"], "failed")
        self.assertEqual(result["t0_ns"], T0)
        self.assertEqual(
            [(slot["slot_index"], slot["reason"], slot["carry_in"])
             for slot in result["expected_slots"]],
            [(2, "previous_frame_busy", True), (3, "previous_frame_busy", False)],
        )
        self.assertEqual(result["delivery_frames"], [])

    def test_post_anchor_stop_preserves_the_original_window(self):
        buffer = self.anchored_run()
        self.record(buffer, "end", T0 + SECOND, last_slot=1, reason="task_stopped")
        result = evaluate(buffer)

        self.assertEqual(result["status"], "failed")
        self.assertEqual(result["t0_ns"], T0)
        self.assertEqual(result["window_end_ns"], WINDOW_END)
        self.assertIn("task_stopped", result["issues"])

    def test_delivery_is_left_open_and_right_closed_and_latency_is_right_open(self):
        buffer = self.anchored_run()
        self.due(buffer, 2, T0)
        start = self.publish(buffer, 2, 18, T0, T0)
        self.complete(buffer, start, T0 + 5 * MILLISECOND)
        self.record(buffer, "ack", T0 + SECOND, **start)
        bin_end = T0 + 10 * SECOND
        self.due(buffer, 3, bin_end - 5 * MILLISECOND)
        first_bin = self.publish(buffer, 3, 19, bin_end - 5 * MILLISECOND, bin_end - 5 * MILLISECOND)
        self.complete(buffer, first_bin, bin_end)
        self.due(buffer, 4, bin_end)
        second_bin = self.publish(buffer, 4, 20, bin_end, bin_end)
        self.complete(buffer, second_bin, bin_end + MILLISECOND)
        self.due(buffer, 5, WINDOW_END - 10 * MILLISECOND)
        right = self.publish(
            buffer, 5, 21, WINDOW_END - 10 * MILLISECOND, WINDOW_END - 5 * MILLISECOND
        )
        self.complete(buffer, right, WINDOW_END)
        self.due(buffer, 6, WINDOW_END)
        beyond = self.publish(buffer, 6, 22, WINDOW_END, WINDOW_END)
        self.complete(buffer, beyond, WINDOW_END + 10 * MILLISECOND)
        result = self.finish(buffer, 6)

        self.assertEqual(result["delivery_frames"], [18, 19, 20, 21])
        self.assertEqual(result["delivery_bins"], [2, 1, 0, 0, 0, 1])
        self.assertEqual([slot["slot_index"] for slot in result["expected_slots"]], [2, 3, 4, 5])
        self.assertEqual(
            [(row["frame_index"], row["latency_ns"]) for row in result["latency_samples"]],
            [(18, 5 * MILLISECOND), (19, 5 * MILLISECOND),
             (20, MILLISECOND), (21, 5 * MILLISECOND)],
        )
        self.assertEqual(result["ack_frames"], [18])

    def test_drain_is_eligible_for_latency_only_and_stops_at_original_deadline(self):
        capture_ns = WINDOW_END - 20 * MILLISECOND
        state_ready_ns = WINDOW_END - MILLISECOND
        deadline_ns = capture_ns + FRAME_DEADLINE
        for offset_ns in (-1, 0, 1):
            with self.subTest(offset_ns=offset_ns):
                buffer = self.anchored_run()
                self.due(buffer, 2, capture_ns)
                tail = self.publish(buffer, 2, 18, capture_ns, state_ready_ns)
                self.complete(buffer, tail, deadline_ns + offset_ns)
                result = self.finish(buffer, 2)

                self.assertEqual(result["t0_ns"], T0)
                self.assertEqual(result["delivery_frames"], [])
                self.assertEqual([slot["slot_index"] for slot in result["expected_slots"]], [2])
                if offset_ns < 0:
                    sample, = result["latency_samples"]
                    self.assertEqual(sample["frame_index"], 18)
                    self.assertEqual(sample["latency_ns"], deadline_ns - 1 - state_ready_ns)
                else:
                    self.assertEqual(result["status"], "failed")
                    self.assertEqual(result["latency_samples"], [])

    def test_bounded_buffer_overflow_is_insufficient_evidence(self):
        buffer = EventBuffer(1)
        self.record(buffer, "launch", LAUNCH)
        self.assertFalse(buffer.record("ready", READY, session_id="render", run_id="run", cycle=0))
        self.assertEqual(len(buffer.records), 1)
        self.assertEqual(buffer.overflow, 1)
        self.assertEqual(evaluate(buffer)["status"], "insufficient_evidence")

    def test_missing_end_is_insufficient_evidence(self):
        result = evaluate(self.anchored_run())
        self.assertEqual(result["status"], "insufficient_evidence")

    def test_skipped_slot_is_insufficient_even_with_a_terminal_record(self):
        buffer = self.anchored_run()
        self.due(buffer, 3, T0 + SECOND)
        third = self.publish(buffer, 3, 18, T0 + SECOND, T0 + SECOND)
        self.complete(buffer, third, T0 + SECOND + MILLISECOND)
        result = self.finish(buffer, 3)

        self.assertEqual(result["status"], "insufficient_evidence")

    def test_reached_slot_missing_outcome_is_insufficient_evidence(self):
        buffer = self.anchored_run()
        self.due(buffer, 2, T0 + SECOND)
        result = self.finish(buffer, 2)

        self.assertEqual(result["status"], "insufficient_evidence")
        self.assertEqual([slot["slot_index"] for slot in result["expected_slots"]], [2])


if __name__ == "__main__":
    unittest.main()
