"""P3 diagnostic tests; only case 07 uses an archived physical observation."""
from pathlib import Path
import sys
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "source"))
from gripper_state_mapping import LEFT, RIGHT, audit_pair, audit_real, contract, load_inputs


class GripperStateMapping(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.cfg = contract(load_inputs())

    def software(self, left, right, unit="m"):
        # Reverse insertion order to verify that binding is by name.
        return audit_pair({RIGHT: right, LEFT: left}, unit, self.cfg, sample_kind="synthetic test")

    def test_01_named_signed_mapping_synthetic(self):
        obj = self.software(-0.0123456, 0.0123456)
        self.assertEqual(obj["named_signed_positions_unchanged_m"], {LEFT: -0.0123456, RIGHT: 0.0123456})
        self.assertEqual(self.cfg["joints"][LEFT]["qpos_address"], 6)
        self.assertEqual(self.cfg["joints"][RIGHT]["qpos_address"], 7)
        self.assertTrue(obj["native_exact_encoding_eligible"])

    def test_02_transposed_sliders_synthetic(self):
        obj = self.software(+0.011, -0.017)
        self.assertFalse(obj["diagnostics"][LEFT]["within_urdf_joint_range"])
        self.assertFalse(obj["diagnostics"][RIGHT]["within_urdf_joint_range"])
        self.assertIn("MODEL_JOINT_BOUNDS_OR_SIGN", obj["ineligible_reasons"])
        self.assertEqual(obj["named_signed_positions_unchanged_m"], {LEFT: 0.011, RIGHT: -0.017})

    def test_03_sign_inversion_synthetic(self):
        obj = self.software(+0.018, +0.018)
        self.assertFalse(obj["diagnostics"][LEFT]["within_mjcf_joint_range"])
        self.assertTrue(obj["diagnostics"][RIGHT]["within_mjcf_joint_range"])
        self.assertFalse(obj["native_exact_encoding_eligible"])

    def test_04_unit_contract_and_wrong_scale_synthetic(self):
        with self.assertRaisesRegex(ValueError, "REQUIRE_METRES"):
            self.software(-24.0, 24.0, unit="mm")
        b = self.software(-24.0, 24.0)
        self.assertIn("MODEL_JOINT_BOUNDS_OR_SIGN", b["ineligible_reasons"])
        self.assertIn("NATIVE_RIGHT_INPUT_OUTSIDE_LIMIT", b["ineligible_reasons"])
        self.assertEqual(b["named_signed_positions_unchanged_m"][RIGHT], 24.0)

    def test_05_single_slider_precheck_not_urdf_range_synthetic(self):
        b = self.software(-0.020, 0.027)
        self.assertEqual(self.cfg["native_right_input_cap_m"], .025)
        self.assertTrue(b["diagnostics"][RIGHT]["within_urdf_joint_range"])
        self.assertFalse(b["native_right_guard_accepts_scalar"])
        self.assertTrue(b["nominal_joint_travel_difference_at_most_50mm"])
        self.assertFalse(b["native_exact_encoding_eligible"])

    def test_06_bilateral_nominal_opening_not_clearance_synthetic(self):
        closed = self.software(0.0, 0.0)
        opened = self.software(-0.025, +0.025)
        self.assertEqual(closed["nominal_joint_travel_difference_m"], 0.0)
        self.assertEqual(opened["nominal_joint_travel_difference_m"], 0.050)
        self.assertEqual(self.cfg["nominal_symmetric_opening_cap_m"], 0.050)
        self.assertFalse(opened["joint_travel_difference_is_cad_surface_clearance"])

    def test_07_real_settle03_preserves_actual(self):
        obj = audit_real()
        self.assertEqual(obj["evidence_class"], "sealed SETTLE-03 observation")
        self.assertEqual(obj["named_signed_positions_unchanged_m"],
                         {LEFT: -0.02499954624715729, RIGHT: 0.02500044422391421})
        self.assertEqual(obj["diagnostics"][RIGHT]["control_reference_m"], 0.025)
        self.assertTrue(obj["diagnostics"][RIGHT]["within_urdf_joint_range"])
        self.assertNotEqual(obj["restored_cad_aperture_m"], obj["nominal_joint_travel_difference_m"])
        self.assertFalse(obj["native_exact_encoding_eligible"])
        self.assertFalse(obj["converted_or_clamped"])
        self.assertEqual(obj["original_native_response"]["error"], "50mm aperture exceeded")

    def test_08_exact_command_cap_accepted_for_mimic_pair_synthetic(self):
        obj = self.software(-.025, +.025)
        self.assertTrue(obj["native_right_guard_accepts_scalar"])
        self.assertTrue(obj["both_within_nominal_actuator_reference_range"])
        self.assertTrue(obj["native_exact_encoding_eligible"])
        self.assertEqual(obj["right_input_minus_native_cap_m"], 0.0)

    def test_09_overlimit_rejected_without_rounding_synthetic(self):
        obj = self.software(-.025001, +.025001)
        self.assertEqual(obj["ineligible_reasons"], ["NATIVE_RIGHT_INPUT_OUTSIDE_LIMIT"])
        self.assertEqual(obj["named_signed_positions_unchanged_m"][RIGHT], .025001)
        self.assertFalse(obj["native_exact_encoding_eligible"])
        self.assertFalse(obj["nominal_joint_travel_difference_at_most_50mm"])

    def test_10_asymmetric_pair_does_not_collapse_to_mimic_synthetic(self):
        obj = self.software(-.017, +.016)
        self.assertTrue(obj["both_within_nominal_actuator_reference_range"])
        self.assertTrue(obj["native_right_guard_accepts_scalar"])
        self.assertEqual(obj["ineligible_reasons"], ["EXACT_DOUBLE_FINGER_UNREPRESENTABLE_BY_NATIVE_MIMIC"])
        self.assertEqual(obj["named_signed_positions_unchanged_m"][LEFT], -.017)
        self.assertFalse(obj["native_exact_encoding_eligible"])
