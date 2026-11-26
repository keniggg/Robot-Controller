"""Software fixtures against the frozen robot geometry, with no physical motion."""

import copy
import os
from pathlib import Path
import shutil
import sys
import tempfile
import unittest


ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
VENDOR = os.environ.get(
    "P0_MUJOCO_VENDOR",
    str(ROOT.parent.parent / "project/vendor/mujoco-3.2.3"),
)
sys.path.insert(0, VENDOR)
os.environ["MUJOCO_GL"] = "disable"
from safety.kinematics_checker import JOINTS, MODEL_SHA256, FrozenRobot, KinematicsChecker  # noqa: E402


class KinematicsSoftwareFixture(unittest.TestCase):
    """Validate configuration, input boundary, numerical checks, and useful rejections."""

    @classmethod
    def setUpClass(cls):
        cls.model_path = Path(os.environ.get("P0_MODEL_DIR", str(ROOT / "models/carton_proxy")))
        cls.robot = FrozenRobot(cls.model_path, MODEL_SHA256)
        cls.checker = KinematicsChecker(cls.robot)
        cls.q = dict(zip(JOINTS, [-0.0015, -0.46, 0.705, 0.0134, -0.874, -1.565, -0.020, 0.020]))
        cls.zero = dict.fromkeys(JOINTS, 0.0)

    def setUp(self):
        self.public_state = {
            "state_validity": True,
            "state_timestamp": 0.0,
            "model_hash": MODEL_SHA256,
            "joint_position": self.q.copy(),
            "joint_velocity": self.zero.copy(),
        }
        self.path = [
            {"time_s": 0.0, "joint_position": self.q.copy()},
            {"time_s": 0.2, "joint_position": {**self.q, "Joint1": self.q["Joint1"] + 0.001}},
        ]
        self.target = {
            **self.robot.reference_fk(self.path[-1]["joint_position"]),
            "source": "software_fixture",
            "certainty": "declared",
        }
        self.bounds = [0.0, 0.05]

    def evaluate(self):
        return self.checker.evaluate(self.public_state, self.path, self.target, self.bounds)

    def assert_rejected_for(self, reason):
        result = self.evaluate()
        self.assertEqual(result["status"], "REJECT")
        self.assertIn(reason, result["reason"])
        self.assertFalse(result["path_reachable_in_model"])

    def test_frozen_bundle_hash_and_topology(self):
        self.assertEqual(self.robot.model_hash, MODEL_SHA256)
        self.assertEqual(len(self.robot.bundle_files), 12)
        model = self.robot.model
        self.assertEqual((model.nq, model.nv, model.nu), (15, 14, 8))

    def test_refuses_different_claimed_model_hash(self):
        with self.assertRaisesRegex(ValueError, "outside_frozen_scope"):
            FrozenRobot(self.model_path, "1" * 64)

    def test_refuses_different_model_bytes_before_compile(self):
        with tempfile.TemporaryDirectory() as directory:
            copy_path = Path(directory) / "bundle"
            shutil.copytree(self.model_path, copy_path)
            with (copy_path / "model.xml").open("ab") as file:
                file.write(b"\n")
            with self.assertRaisesRegex(ValueError, "model_package_hash_mismatch"):
                FrozenRobot(copy_path, MODEL_SHA256)

    def test_actual_frozen_fk_and_finite_difference(self):
        control_check_start = self.robot.unchanged_state_checks
        result = self.evaluate()
        self.assertEqual(result["status"], "PASS")
        self.assertTrue(result["path_reachable_in_model"])
        self.assertEqual([row["time_s"] for row in result["samples"]], [0.0, 0.1, 0.2])
        self.assertLess(result["max_fk_reference_position_error_m"], 1e-12)
        self.assertLess(result["max_fk_reference_rotation_error_rad"], 1e-12)
        self.assertLess(result["max_jacobian_position_fd_error_m_per_rad"], 1e-8)
        self.assertLess(result["max_jacobian_rotation_fd_error_rad_per_rad"], 1e-8)
        self.assertEqual(self.robot.unchanged_state_checks - control_check_start, 39)

    def test_equivalent_quaternion_sign_has_same_orientation(self):
        self.target["quaternion_wxyz"] = [-x for x in self.target["quaternion_wxyz"]]
        self.assertEqual(self.evaluate()["status"], "PASS")

    def test_different_endpoint_position_is_rejected(self):
        self.target["position_m"][1] += 0.01
        self.assert_rejected_for("candidate_endpoint_not_at_declared_target")

    def test_path_joint_limit_violation(self):
        self.path[-1]["joint_position"]["Joint1"] = self.robot.joint_bounds["Joint1"][1] + 0.001
        self.assert_rejected_for("joint_position_limit_violation")

    def test_path_gripper_opening_limit_violation(self):
        self.path[-1]["joint_position"].update(left_finger=-0.030, right_finger=0.030)
        self.assert_rejected_for("gripper_opening_limit_violation")

    def test_path_cannot_start_from_different_public_state(self):
        self.path[0]["joint_position"]["Joint2"] += 0.001
        self.assert_rejected_for("candidate_path_start_state_mismatch")

    def test_public_state_model_hash_mismatch(self):
        self.public_state["model_hash"] = "1" * 64
        self.assert_rejected_for("public_state_model_hash_mismatch")

    def test_frame_and_target_certainty(self):
        self.target["frame"] = "camera"
        self.assert_rejected_for("target_frame_mismatch")
        self.target.update(frame="world", certainty="uncertain")
        self.assert_rejected_for("target_position_uncertain")

    def test_unverified_visual_target_source(self):
        self.target["source"] = "visual_estimated_target"
        self.assert_rejected_for("target_source_unverified")

    def test_equal_path_timestamps_rejected(self):
        self.path[-1]["time_s"] = 0.0
        self.assert_rejected_for("candidate_path_time_must_start_zero_and_strictly_increase")

    def test_invalid_joint_payload_rejected(self):
        public = copy.deepcopy(self.public_state)
        self.public_state["joint_velocity"]["left_finger"] = True
        self.assert_rejected_for("public_joint_values_not_numeric")
        self.public_state = public
        self.path[-1]["joint_position"]["Joint6"] = float("nan")
        self.assert_rejected_for("public_joint_values_not_numeric")

    def test_finger_projection_delta_matches_change_in_feedback_gap(self):
        a = self.robot.finger_projected_mesh_gap(self.q)
        q2 = {**self.q, "left_finger": -0.024, "right_finger": 0.024}
        b = self.robot.finger_projected_mesh_gap(q2)
        self.assertAlmostEqual(b - a, 0.008, places=11)
        self.assertGreater(a, 0.03999)
        self.assertLess(a, 0.04)


if __name__ == "__main__":
    unittest.main(verbosity=2)
