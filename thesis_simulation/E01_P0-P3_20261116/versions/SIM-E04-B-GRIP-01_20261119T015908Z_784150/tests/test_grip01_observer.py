"""Observer fixtures and read-only source1562 replay, never a physical trial."""
import os
from pathlib import Path
import tempfile
import unittest

from simulation_validation import grip01_observer as obs


DEFAULT_VERSIONS = "/home/zhuyupei/ssd_data/大论文/E01_P0-P3_20261116/versions"
VERSIONS = Path(os.environ.get("GRIP01_TEST_VERSIONS", DEFAULT_VERSIONS))
REUSE = "SIM-REUSE-01_20261119T012026Z_3b8ebc"
SUPPORT = dict(body1="detected_support", body2="diagnostic_target", target_finger=False,
               normal_force_n=1., distance_m=-.0001)


def public(step):
    return dict(step=step, time_s=step * obs.DT, joint_position=[0.] * 8,
                joint_velocity=[0.] * 8, actual_cad_aperture_m=.02, coordinate_opening_m=.02,
                written_reference=[0.] * 8, commanded_gap_m=.02, joint_limits_ok=True,
                command_limits_ok=True)


def packet(source, decision, left=.1, right=.1):
    return dict(source_step=source, source_time_s=source * obs.DT, source_tick=source // obs.CADENCE,
                delivery_step=decision, delivery_time_s=decision * obs.DT, source_monotonic_ns=1,
                delivery_monotonic_ns=2, left=left, right=right, valid_left=True, valid_right=True)


class ObserverTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.bundle = obs.FrozenDefinitions(VERSIONS)

    def test_first_sample_missing_in_30_ms_delay(self):
        producer = obs.SensorProducer(self.bundle, "FIXTURE", {"delay_steps": 15})
        raw = producer.acquire(5, .01, [SUPPORT], 1)
        self.assertEqual(raw["scheduled_delivery_step"], 20)
        c = obs.FeatureConsumer(self.bundle, "FIXTURE")
        for step in (5, 10, 15):
            self.assertEqual(c.accept(public(step), producer.deliver(step, step * obs.DT), "fixture")["status"],
                             "missing")
        out = c.accept(public(20), producer.deliver(20, .04), "fixture")
        self.assertEqual(out["status"], "valid")
        self.assertEqual(out["input"]["contact"]["input_age_s"], .03)

    def test_freshness_does_not_reset_after_reuse(self):
        c = obs.FeatureConsumer(self.bundle, "FIXTURE")
        self.assertEqual(c.accept(public(5), [packet(5, 5)], "fixture")["advice"]["proposed_action"],
                         "STOP_CLOSING")
        reused = c.accept(public(25), [], "fixture")
        self.assertEqual(reused["status"], "valid")
        self.assertFalse(reused["new_sample"])
        self.assertEqual(reused["input"]["contact"]["input_age_s"], .04)
        expired = c.accept(public(30), [], "fixture")
        self.assertEqual(expired["status"], "expired")
        self.assertFalse(expired["r0"]["methods"][obs.R0]["decision_valid"])
        self.assertEqual(expired["advice"]["proposed_action"], "ABSTAIN_UNSAFE")
        self.assertFalse(expired["advice"]["motion_permitted"])

    def test_truth_future_and_duplicate_refused(self):
        c = obs.FeatureConsumer(self.bundle, "FIXTURE")
        with self.assertRaisesRegex(ValueError, "public"):
            c.accept(dict(public(5), contact_label=0), [], "fixture")
        with self.assertRaisesRegex(ValueError, "future tactile"):
            c.accept(public(5), [packet(10, 10)], "fixture")
        with self.assertRaisesRegex(ValueError, "future tactile"):
            c.accept(public(5), [dict(packet(5, 5), normal_force_N=100.)], "fixture")
        c.accept(public(5), [packet(5, 5)], "fixture")
        with self.assertRaisesRegex(ValueError, "Duplicate/out-of-order"):
            c.accept(public(10), [packet(5, 10)], "fixture")

    def test_native_bound_force_filter(self):
        producer = obs.SensorProducer(self.bundle, "FIXTURE", {})
        right = dict(body1="Link8", body2="diagnostic_target", target_finger=True,
                     normal_force_n=.3, distance_m=-.000002)
        positive_gap = dict(right, distance_m=.000001)
        noise = dict(right, normal_force_n=self.bundle.force_cutoff)
        raw = producer.acquire(5, .01, [SUPPORT, right, positive_gap, noise], 1)
        self.assertEqual((raw["left"], raw["right"]), (0., .5))

    def test_archived_callbacks_match_full_frozen_projection(self):
        source = VERSIONS / REUSE / "native_runs/fixed_close/physics"
        audit = obs.read(source / "model_audit.json")
        with tempfile.TemporaryDirectory(prefix="grip01_observer_") as scratch:
            replay = Path(scratch)
            conditions = (
                ("nominal", {}, 0, 0),
                ("delay30", {"delay_steps": 15}, 3, 0),
                ("drop_burst", {"drop_source_ticks": list(range(85, 108))}, 0, 19),
            )
            for name, policy, missing, expired in conditions:
                out = obs.LiveObserver(replay / name, VERSIONS, "read_only_source1562_fixture", obs.MODEL,
                                       audit["original_joint_ranges"], audit["actuator_ctrlrange"], policy)
                try:
                    for row in obs.lines(source / "round_00/trajectory.jsonl"):
                        out.after_step(row["real_mj_step_calls"], row["simulation_time_sec"],
                                       row["phase"], row["measurement"])
                finally:
                    out.close()
                self.assertEqual(out.counts["decisions"], 800)
                self.assertEqual(out.counts["missing"], missing)
                self.assertEqual(out.counts["expired"], expired)
                obs.offline_recompute(VERSIONS, replay / name, replay / (name + "_recompute"))
                result = obs.read(replay / (name + "_recompute") / "online_offline_match.json")
                self.assertEqual(result["exact_online_r0"], 800)
                self.assertEqual(result["exact_online_advice"], 800)
                self.assertEqual(result["prefix_advice_exact_matches"], 400)


if __name__ == "__main__":
    unittest.main()
