"""Focused software-only tests of the r27 research reference interruption."""
import unittest

from simulation_validation.grip01_stop import GripStop, HOLD_PHASE


ARM = (0.03, -0.14, 0.04, 0.1, 0.78, -0.77)


def reference(opening):
    return ARM + (-opening / 2.0, opening / 2.0)


class GripStopTests(unittest.TestCase):
    def setUp(self):
        self.events = []
        self.grip = GripStop("original-run", "G1", "frozen-curve", reference(.05), reference(.04),
                             2, 4, emit=self.events.append)
        self.applied = reference(.05)
        self.index = 0

    def step(self, ref, phase):
        clock = self.index * .002
        self.applied = self.grip.command(ref, self.applied, phase, self.index, clock)
        self.grip.written(self.applied, self.index, clock)
        self.index += 1
        self.grip.feedback(self.applied, (0.0,) * 8, self.applied[-1] - self.applied[-2],
                           self.index, self.index * .002)

    def activate(self):
        self.step(reference(.05), "close_support_preparation")
        self.step(reference(.05), "close_support_preparation")
        self.step(reference(.05), "finger_closing")
        self.step(reference(.047), "finger_closing")

    def request(self, request_id="one", run="original-run", curve="frozen-curve",
                step=None, time_s=None):
        step = self.index if step is None else step
        time_s = self.index * .002 if time_s is None else time_s
        return self.grip.request(request_id, run, curve, step, time_s, "software fixture")

    def test_startup_and_unconfirmed_first_close_cannot_stop_active_curve(self):
        self.assertEqual(self.request()["reason"], "CURVE_NOT_ACTIVE")
        self.step(reference(.05), "close_support_preparation")
        self.step(reference(.05), "close_support_preparation")
        self.applied = self.grip.command(reference(.05), self.applied, "finger_closing", 2, .004)
        self.grip.written(self.applied, 2, .004)
        self.assertEqual(self.request("two")["reason"], "CURVE_NOT_ACTIVE")
        self.assertFalse(self.grip.latched)
        self.grip.feedback(self.applied, (0.0,) * 8, .05, 3, .006)
        self.index = 3
        self.assertTrue(self.grip.active)
        self.assertTrue(self.request("three")["accepted"])

    def test_hold_ref_receipts_and_same_arm_reference(self):
        self.activate()
        expected = self.applied
        self.assertTrue(self.request()["accepted"])
        self.assertEqual(self.grip.holding_reference(), expected)
        self.step(None, HOLD_PHASE)
        self.step(None, HOLD_PHASE)
        self.assertEqual(self.applied, expected)
        names = [row["event"] for row in self.events]
        self.assertEqual(names, ["stop_sent", "stop_received", "stop_adjudicated",
                                 "hold_reference_selected", "hold_reference_written",
                                 "hold_feedback_confirmed"])
        selected, written, feedback = self.events[-3:]
        self.assertEqual(selected["next_integration_step"], 5)
        self.assertEqual(written["step"], 4)
        self.assertEqual(feedback["step"], 5)
        self.assertEqual(feedback["effective_write_step"], 4)
        self.assertFalse(feedback["physical_stop_claimed"])
        self.assertEqual(self.grip.summary()["verified_held_steps"], 2)
        self.assertEqual(self.applied[:6], ARM)

    def test_duplicate_conflicting_stale_and_wrong_scope_rejected(self):
        self.activate()
        self.assertEqual(self.request("wrong-run", run="old")["reason"], "STALE_OR_WRONG_CURVE")
        self.assertEqual(self.request("wrong-curve", curve="other")["reason"], "STALE_OR_WRONG_CURVE")
        self.assertEqual(self.request("past", step=3)["reason"], "STALE_OR_FUTURE_REQUEST")
        self.assertEqual(self.request("future", step=5)["reason"], "STALE_OR_FUTURE_REQUEST")
        self.assertEqual(self.request("nonfinite", time_s=float("nan"))["reason"], "STALE_OR_FUTURE_REQUEST")
        self.assertTrue(self.request()["accepted"])
        self.assertEqual(self.request()["reason"], "DUPLICATE_IDEMPOTENT")
        self.assertEqual(self.request("one", curve="other")["reason"], "CONFLICTING_REQUEST_ID")
        self.assertEqual(self.request("later")["reason"], "ALREADY_LATCHED")
        self.assertEqual(self.grip.holding_reference(), reference(.047))

    def test_old_closing_curve_cannot_advance_after_latch(self):
        self.activate()
        self.request()
        with self.assertRaisesRegex(RuntimeError, "OLD_CLOSING_CURVE_REUSED"):
            self.grip.command(reference(.046), self.applied, "finger_closing", 4, .008)
        self.assertEqual(self.grip.summary()["blocked_old_curve_attempts"], 1)
        self.assertEqual(self.grip.summary()["old_curve_resumed_count"], 0)
        self.step(None, HOLD_PHASE)
        self.assertEqual(self.applied, reference(.047))

    def test_original_limits_nonincreasing_and_arm_scope(self):
        self.activate()
        with self.assertRaisesRegex(ValueError, "50MM_ENVELOPE"):
            self.grip.command(reference(.1), self.applied, "finger_closing", 4, .008)
        with self.assertRaisesRegex(RuntimeError, "NOT_MONOTONIC"):
            self.grip.command(reference(.048), self.applied, "finger_closing", 4, .008)
        with self.assertRaisesRegex(RuntimeError, "NOT_MONOTONIC"):
            self.grip.command(reference(.025), self.applied, "finger_closing", 4, .008)
        changed_arm = (ARM[0] + .0001,) + ARM[1:] + reference(.046)[-2:]
        with self.assertRaisesRegex(RuntimeError, "ARM_REFERENCE_CHANGED"):
            self.grip.command(changed_arm, self.applied, "finger_closing", 4, .008)

    def test_no_feedback_confirmation_without_exact_actuator_commit(self):
        self.activate()
        self.request()
        self.grip.command(None, self.applied, HOLD_PHASE, 4, .008)
        with self.assertRaisesRegex(RuntimeError, "DID_NOT_COMMIT"):
            self.grip.written(reference(.046), 4, .008)
        with self.assertRaisesRegex(RuntimeError, "WITHOUT_MATCHING_WRITE"):
            self.grip.feedback(reference(.047), (0.0,) * 8, .047, 5, .010)
        self.assertIsNone(self.grip.summary()["first_hold_feedback"])

    def test_integrated_clock_and_pending_write_fail_closed(self):
        self.activate()
        with self.assertRaisesRegex(RuntimeError, "TIME_ORDER"):
            self.grip.command(reference(.046), self.applied, "finger_closing", 4, .010)
        self.grip.command(reference(.046), self.applied, "finger_closing", 4, .008)
        with self.assertRaisesRegex(RuntimeError, "PREVIOUS_STEP_UNCONFIRMED"):
            self.grip.command(reference(.046), self.applied, "finger_closing", 4, .008)

    def test_nominal_source_close_never_claims_protection_intervention(self):
        self.activate()
        self.step(reference(.043), "finger_closing")
        self.step(reference(.0401), "finger_closing")
        self.step(reference(.04), "contact_hold")
        self.assertEqual(self.request()["reason"], "CURVE_NOT_ACTIVE")
        self.assertIsNone(self.grip.summary()["first_hold_feedback"])
        self.assertEqual(self.applied, reference(.04))


if __name__ == "__main__":
    unittest.main()
