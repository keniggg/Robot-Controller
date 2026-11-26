"""Explicitly synthetic fixtures; numeric inputs are not physical limits."""
from dataclasses import replace
from math import cos, sin
import sys
from pathlib import Path
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "source"))
from staged_settling_guard import BOUND_NAMES, Checker, Contact, Policy, Sample

MODEL, SCENE, FIXTURE, INITIAL, EVIDENCE = (x * 64 for x in "abcde")
RUN = "software-fixture-do-not-promote"
PAIR = Contact("target_obb", "carton_work_support_geom", -.00005, 20,
               True, .02, 1., True)
# Arbitrary software edge cases so the tests exercise different branches. None
# of these numbers establish a physical tolerance or represent a real run.
POLICY = Policy("TEST_FIXTURE", MODEL, SCENE, FIXTURE, INITIAL,
                .0002, .00040, .00015, .008, .010, .00014, 2, .00005, 1e-6,
                tuple((name, EVIDENCE) for name in sorted(BOUND_NAMES)))


def sample(step, **changes):
    return replace(Sample(RUN, step, step*.002, (0., 0., 0.),
                          (1., 0., 0., 0.), (0., 0., 0.), (0., 0., 0.),
                          .02, (PAIR,) if step else (), True, True, True,
                          True, ("%064x" % step) if step else INITIAL), **changes)


def checker(policy=POLICY, fixture=True, **changes):
    args = dict(source_model_sha256=MODEL, source_scene_sha256=SCENE,
                source_fixture_sha256=FIXTURE, source_run_id=RUN, allow_test_fixture=fixture)
    args.update(changes)
    return Checker(policy, **args)


def started():
    c = checker()
    c.observe(sample(0))
    return c


class StagedGuardTests(unittest.TestCase):
    def test_p3_01_vertical_recorded_separately(self):
        r = started().observe(sample(1, position_m=(0., 0., -.00030),
                                     linear_m_s=(0., 0., -.010)))
        self.assertEqual(r.phase, "PREPARATION_SETTLING")
        self.assertEqual(r.reason, "SPEED_ABOVE_LIMIT")
        self.assertEqual(r.horizontal_m, 0.)
        self.assertEqual(r.vertical_m, -.00030)
        self.assertTrue(r.historical_limit_exceeded)

    def test_p3_02_horizontal_drift_blocked(self):
        self.assertEqual(started().observe(sample(1, position_m=(.00021, 0., 0.))).reason,
                         "HORIZONTAL_DRIFT")

    def test_p3_03_tilt_blocked(self):
        q = (cos(.005), sin(.005), 0., 0.)
        self.assertEqual(started().observe(sample(1, orientation_wxyz=q)).reason,
                         "ORIENTATION_BOUND")

    def test_p3_04_support_loss_and_region_exit_blocked(self):
        c = started()
        self.assertEqual(c.observe(sample(1)).phase, "STATIONARY_QUALIFICATION")
        self.assertEqual(c.observe(sample(2, contacts=())).reason,
                         "SUPPORT_LOST_AFTER_ESTABLISHMENT")
        self.assertEqual(started().observe(sample(1, footprint_clearance_m=-.001)).reason,
                         "OUTSIDE_FINITE_SUPPORT_REGION")

    def test_p3_05_forbidden_robot_collision_blocked(self):
        self.assertEqual(started().observe(sample(1, collision_clear=False)).reason,
                         "FORBIDDEN_COLLISION")

    def test_p3_06_deep_penetration_blocked(self):
        deeply_penetrating = replace(PAIR, distance_m=-.000141)
        self.assertEqual(started().observe(sample(1, contacts=(deeply_penetrating,))).reason,
                         "EXCESS_SUPPORT_PENETRATION")

    def test_p3_07_numeric_instability_blocked(self):
        self.assertEqual(started().observe(sample(1, position_m=(0., 0., float("nan")))).reason,
                         "INVALID_OR_NONFINITE_SAMPLE")
        self.assertEqual(started().observe(sample(1, finite_and_numerically_normal=False)).reason,
                         "NUMERICAL_STATE_FAILURE")

    def test_p3_08_unsolved_no_upward_or_wrong_pair_blocked(self):
        for unqualified in (replace(PAIR, efc_address=-1),
                            replace(PAIR, solver_contact_constraint=False),
                            replace(PAIR, normal_force_n=0.),
                            replace(PAIR, normal_up_dot=-1.),
                            replace(PAIR, distance_m=1e-9)):
            with self.subTest(unqualified=unqualified):
                self.assertEqual(started().observe(sample(1, contacts=(unqualified,))).reason,
                                 "NO_SOLVED_UPWARD_SUPPORT")
        wrong = replace(PAIR, geom2="other_support")
        self.assertEqual(started().observe(sample(1, contacts=(wrong,))).reason,
                         "INVALID_SUPPORT_PAIR_OR_EVIDENCE")
        self.assertEqual(started().observe(sample(1, contacts=(PAIR, PAIR))).reason,
                         "DUPLICATE_SUPPORT_CONSTRAINT_EVIDENCE")

    def test_p3_09_200ms_requires_101_consecutive_boundaries(self):
        c = started()
        for i in range(1, 101):
            r = c.observe(sample(i))
        self.assertEqual((r.phase, r.reason, r.window_s),
                         ("STATIONARY_QUALIFICATION", "WINDOW_INCOMPLETE", .198))
        r = c.observe(sample(101))
        self.assertEqual((r.phase, r.window_s), ("STATIONARY_QUALIFIED", .200))

    def test_p3_10_restoration_rejects_unqualified_and_other_identity(self):
        c = started()
        args = dict(source_run_id=RUN, source_step=101, state_sha256=sample(101).state_sha256,
                    model_sha256=MODEL, scene_sha256=SCENE, fixture_sha256=FIXTURE)
        self.assertEqual(c.screen_restore_candidate(**args), "RESTORE_SOURCE_NOT_QUALIFIED")
        for i in range(1, 102):
            c.observe(sample(i))
        for field, wrong in (("source_run_id", "other"), ("source_step", 17),
                             ("state_sha256", INITIAL), ("scene_sha256", MODEL)):
            with self.subTest(field=field):
                self.assertEqual(c.screen_restore_candidate(**dict(args, **{field: wrong})),
                                 "RESTORE_SOURCE_IDENTITY_MISMATCH")
        self.assertEqual(c.screen_restore_candidate(**args),
                         "OFFLINE_IDENTITY_ONLY_REQUIRES_ORIGINAL_RUNTIME_REVALIDATION")

    def test_missing_policy_sources_fail_closed(self):
        self.assertEqual(checker(None).result.reason, "STAGED_POLICY_UNAVAILABLE")
        self.assertEqual(checker(fixture=False).result.reason, "STAGED_POLICY_UNAVAILABLE")
        self.assertEqual(checker(replace(POLICY, bound_sources=())).result.reason,
                         "STAGED_POLICY_BOUND_PROVENANCE_MISSING")
        self.assertEqual(checker(source_model_sha256=FIXTURE).result.reason,
                         "STAGED_SOURCE_IDENTITY_MISMATCH")

    def test_clock_gap_and_initial_state_mismatch_latch_block(self):
        c = started()
        r = c.observe(sample(2))
        self.assertEqual(r.reason, "INVALID_OR_DISCONTINUOUS_CLOCK")
        self.assertIs(c.observe(sample(1)), r)
        self.assertEqual(checker().observe(sample(0, state_sha256=SCENE)).reason,
                         "STAGED_INITIAL_STATE_IDENTITY_OR_CONTACT_MISMATCH")
        self.assertEqual(started().observe(sample(1, run_id="other")).reason,
                         "STAGED_SAMPLE_RUN_ID_MISMATCH")

    def test_window_drift_resets_even_with_low_speed(self):
        c = started()
        c.observe(sample(1))
        r = c.observe(sample(2, position_m=(0., 0., -.00006)))
        self.assertEqual(r.reason, "STABLE_WINDOW_DRIFT")
        self.assertEqual(r.window_position_diameter_m, .00006)
        self.assertEqual(c.observe(sample(3)).window_s, 0.)

    def test_temporary_speed_cannot_bridge_windows(self):
        c = started()
        for i in range(1, 101):
            c.observe(sample(i))
        self.assertEqual(c.observe(sample(101, linear_m_s=(0., 0., -.002))).reason,
                         "SPEED_ABOVE_LIMIT")
        self.assertEqual(c.observe(sample(102)).window_s, 0.)

    def test_support_deadline_and_fixed_reference(self):
        c = started()
        self.assertEqual(c.observe(sample(1, contacts=())).reason, "WAITING_FOR_SUPPORT")
        self.assertEqual(c.observe(sample(2, contacts=())).reason,
                         "SUPPORT_NOT_ESTABLISHED_BY_DEADLINE")
        self.assertEqual(started().observe(sample(1, reference_unchanged=False)).reason,
                         "ORIGINAL_ROBOT_GUARD_OR_REFERENCE_FAILURE")

    def test_zero_or_negative_clearance_does_not_override_contract(self):
        r = started().observe(sample(1, footprint_clearance_m=.009,
                                     position_m=(0., 0., -.0002)))
        self.assertEqual(r.reason, "OUTSIDE_FINITE_SUPPORT_REGION")

    def test_budget_exhausted_when_window_too_short(self):
        c = checker(replace(POLICY, max_steps=2))
        for i in range(3):
            r = c.observe(sample(i))
        self.assertEqual((r.phase, r.reason, r.window_s),
                         ("BLOCKED", "STEP_BUDGET_EXHAUSTED", .002))


if __name__ == "__main__":
    unittest.main(verbosity=2)
