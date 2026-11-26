"""Collision checks. Fixtures and static geometry queries never actuate."""

from copy import deepcopy
import json
import os
from pathlib import Path
import unittest

import numpy as np

from safety.collision_checker import FrozenCollisionChecker, PairGap, PairMotion, swept_check
from safety.collision_checker.fixtures import fixture_result
from safety.kinematics_checker import FrozenRobot

ROOT = Path(os.environ.get("P0_PACKAGE_ROOT", Path(__file__).resolve().parents[1]))
IFACE = Path(os.environ.get("P0_IFACE_ROOT", ROOT.parent / "SIM-E04-B-IFACE_20261118T154446Z_1fdf3f"))


class AnalyticFixtureTests(unittest.TestCase):
    kind = "software_fixture"

    def test_safe_path(self):
        result = fixture_result("clear_path", include_dense_reference=True)
        self.assertEqual(result["result"]["status"], "PASS")
        self.assertGreater(result["result"]["minimum_collision_clearance"], .001)
        minimum = min(row["signed_clearance_m"] for row in result["dense_reference"])
        self.assertLessEqual(result["result"]["minimum_collision_clearance"], minimum)

    def test_start_collision(self):
        self.assertEqual(fixture_result("start_collision")["result"]["reason"], "START_COLLISION")

    def test_end_collision(self):
        self.assertEqual(fixture_result("end_collision")["result"]["reason"], "END_COLLISION")

    def test_middle_penetration_with_clear_endpoints(self):
        case = fixture_result("middle_penetration")
        self.assertTrue(all(gap > 0 for gap in case["endpoint_signed_clearance_m"]))
        self.assertEqual(case["result"]["reason"], "INTERIOR_COLLISION")
        self.assertEqual(case["result"]["witness"]["time_s"], .5)

    def test_offcenter_penetration_requires_adaptive_subdivision(self):
        case = fixture_result("offcenter_penetration")
        self.assertEqual(case["result"]["reason"], "INTERIOR_COLLISION")
        self.assertTrue(all(gap > 0 for gap in case["endpoint_signed_clearance_m"]))
        self.assertEqual(case["result"]["witness"]["time_s"], .25)
        self.assertGreater(case["result"]["query_count"], 3)

    def test_self_collision(self):
        case = fixture_result("self_collision")
        self.assertEqual(case["result"]["reason"], "INTERIOR_COLLISION")
        self.assertEqual(case["result"]["witness"]["pair"], "moving_link_1~moving_link_2")

    def test_graze_rejected_no_penetration(self):
        case = fixture_result("near_graze", include_dense_reference=True)
        self.assertGreater(min(p["signed_clearance_m"] for p in case["dense_reference"]), 0)
        self.assertEqual(case["result"]["status"], "BLOCKED")
        self.assertEqual(case["result"]["reason"], "CLEARANCE_NOT_PROVEN")
        self.assertIsNone(case["result"]["minimum_collision_clearance"])

    def test_query_timeout_is_fail_closed(self):
        result = fixture_result("path_budget_timeout")["result"]
        self.assertEqual(result["reason"], "PATH_TIMEOUT")
        self.assertEqual(result["query_count"], 2)

    def test_wall_clock_timeout_is_fail_closed(self):
        times = iter((0., 0., 1.))
        result = swept_check(
            [(0., np.array([0.])), (1., np.array([1.]))], [PairMotion("p", (1.,))],
            lambda _: [PairGap(10.)], margin_m=.001, numerical_allowance_m=1e-7,
            max_depth=2, max_queries=4, timeout_s=.1, clock=lambda: next(times),
        )
        self.assertEqual(result["reason"], "PATH_TIMEOUT")

    def test_missing_collision_data_is_fail_closed(self):
        result = fixture_result("missing_collision_data")["result"]
        self.assertEqual(result["reason"], "COLLISION_DATA_MISSING")


class FrozenRequestContractTests(unittest.TestCase):
    kind = "software_fixture_with_frozen_model_input"

    @classmethod
    def setUpClass(cls):
        cls.config = json.loads((ROOT / "configs/collision_scene.json").read_text())
        model_dir = ROOT / "models/carton_proxy"
        if not model_dir.is_dir():
            model_dir = IFACE / "models/carton_proxy"
        cls.robot = FrozenRobot(model_dir, cls.config["model_package_hash"])
        cls.checker = FrozenCollisionChecker(cls.robot, cls.config)

    def setUp(self):
        q = {name: (low + high) / 2 for name, (low, high) in self.robot.joint_bounds.items()}
        self.state = {"model_hash": self.config["model_package_hash"], "state_validity": True,
                      "joint_position": q}
        self.path = [{"time_s": t, "joint_position": deepcopy(q)} for t in (0.0, 1.0)]

    def test_model_hash_mismatch(self):
        self.state["model_hash"] = "0" * 64
        self.assertEqual(self.checker.evaluate(self.state, self.path)["reason"], "MODEL_HASH_MISMATCH")

    def test_start_state_mismatch(self):
        self.state["joint_position"]["Joint1"] += .002
        self.assertEqual(self.checker.evaluate(self.state, self.path)["reason"], "START_STATE_MISMATCH")

    def test_joint_limit_violation(self):
        self.path[-1]["joint_position"]["Joint1"] = 9.
        self.assertEqual(self.checker.evaluate(self.state, self.path)["reason"], "JOINT_POSITION_LIMIT")

    def test_uncertain_target(self):
        config = deepcopy(self.config)
        config["target_proxy"]["pose_certain_for_scope"] = False
        receipt = FrozenCollisionChecker(self.robot, config).evaluate(self.state, self.path)
        self.assertEqual(receipt["reason"], "TARGET_POSE_UNCERTAIN")

    def test_missing_frozen_support_data(self):
        config = deepcopy(self.config)
        del config["tabletop_proxy"]
        receipt = FrozenCollisionChecker(self.robot, config).evaluate(self.state, self.path)
        self.assertEqual(receipt["reason"], "COLLISION_DATA_MISSING")

    def test_scene_pose_mismatch(self):
        config = deepcopy(self.config)
        config["tabletop_proxy"]["position_m"][2] += .001
        receipt = FrozenCollisionChecker(self.robot, config).evaluate(self.state, self.path)
        self.assertEqual(receipt["reason"], "SCENE_POSE_MISMATCH")

    def test_frozen_inventory_preserves_adjacent_pairs_and_declares_unknowns(self):
        result = self.checker.coverage_inventory()
        self.assertEqual(sum(result["pair_counts"].values()), 64)
        self.assertEqual(result["frozen_model_body_contact_exclude_count"], 1)
        self.assertIn("robot_self:base_link~Link1", result["evaluated_pairs"])
        self.assertIn("support_table_edges_legs_surrounds_and_mount_interface",
                      result["remaining_scene_unknowns"])

    def test_static_pair_query_never_grants_physical_permission(self):
        result = self.checker.evaluate(self.state, self.path)
        self.assertIn(result["status"], {"COLLISION", "BLOCKED"})
        self.assertFalse(result["motion_permission_granted"])
        self.assertFalse(result["full_scene_coverage"])


if __name__ == "__main__":
    unittest.main()
