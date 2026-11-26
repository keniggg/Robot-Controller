"""Software contracts only. None of these fixtures has motion authority."""

from copy import deepcopy
from dataclasses import fields
import json
import unittest

from safety.certificates import MotionCertificate, canonical_sha256, preflight, verify
from scripts.certificate_audit import SCHEMA_GROUPS, fixture_inputs, invalidation_cases


class MotionCertificateTests(unittest.TestCase):
    def setUp(self):
        self.request, self.kinematics, self.collision, self.dynamics = fixture_inputs()

    def build(self, **window):
        window = {"checked_at": 2.0, "valid_for_s": 0.25, **window}
        result = preflight(self.request, self.kinematics, self.collision, self.dynamics, **window)
        self.assertIs(result.motion_permitted, False)
        return result

    def confirm(self, record, now=2.1):
        result = verify(record, self.request, self.kinematics, self.collision, self.dynamics, now=now)
        self.assertIs(result["motion_permitted"], False)
        self.assertEqual(result["motion_certificate_generation"], "unavailable")
        return result

    def test_fixture_contract_accepts_only_non_authorizing_match(self):
        self.assertEqual(self.confirm(self.build())["status"], "NON_AUTHORIZING_FIXTURE_MATCH")

    def test_scope_binding(self):
        record = self.build()
        self.request["target_scope"] = "alternative_fixture"
        self.assertEqual(self.confirm(record)["reason"], "certificate_target_scope_mismatch")

    def test_action_binding(self):
        record = self.build()
        self.request["action_type"] = "NO_PAYLOAD_GRIPPER_PATH"
        self.assertEqual(self.confirm(record)["reason"], "certificate_action_type_mismatch")

    def test_opening_range_binding(self):
        record = self.build()
        self.request["gripper_opening_bounds_m"] = [0.01, 0.04]
        self.assertEqual(self.confirm(record)["reason"], "certificate_gripper_opening_bounds_mismatch")

    def test_all_reported_invalidation_cases_match(self):
        result = invalidation_cases()
        self.assertGreaterEqual(result["case_count"], 12)
        self.assertEqual(result["positive_motion_permissions"], 0)
        self.assertTrue(all(case["passed"] for case in result["cases"]), result["cases"])

    def test_current_time_before_window(self):
        self.assertEqual(self.confirm(self.build(), now=1.999)["reason"], "certificate_not_yet_valid")

    def test_current_time_non_finite(self):
        self.assertEqual(self.confirm(self.build(), now=float("nan"))["reason"], "validity_clock_or_window_invalid")

    def test_exact_expiration_boundary(self):
        record = self.build()
        self.assertEqual(self.confirm(record, now=2.0)["status"], "NON_AUTHORIZING_FIXTURE_MATCH")
        self.assertEqual(self.confirm(record, now=2.249999)["status"], "NON_AUTHORIZING_FIXTURE_MATCH")
        self.assertEqual(self.confirm(record, now=2.25)["reason"], "certificate_expired")

    def test_non_positive_ttl(self):
        record = self.build(valid_for_s=0)
        self.assertIsNone(record.valid_until)
        self.assertIn("validity_window_missing_or_invalid", record.blocked_reasons)
        self.assertEqual(self.confirm(record)["reason"], "validity_clock_or_window_invalid")

    def test_explicitly_uncertain_visual_target(self):
        record = self.build()
        self.request["target_state"]["source"] = "visual_estimated_target"
        self.assertEqual(self.confirm(record)["reason"], "target_state_missing_invalid_or_uncertain")

    def test_state_not_valid(self):
        record = self.build()
        self.request["start_state"]["state_validity"] = False
        self.assertEqual(self.confirm(record)["reason"], "start_state_missing_or_invalid")

    def test_path_not_anchored(self):
        record = self.build()
        self.request["path"][0]["joint_position"]["Joint1"] = -0.03
        self.assertEqual(self.confirm(record)["reason"], "path_missing_invalid_or_not_anchored")

    def test_path_timestamp_reverses(self):
        record = self.build()
        self.request["path"][-1]["time_s"] = -0.25
        self.assertEqual(self.confirm(record)["reason"], "path_missing_invalid_or_not_anchored")

    def test_collision_receipt_for_another_path(self):
        self.collision["path_hash"] = "b" * 64
        record = self.build()
        self.assertEqual(record.continuous_collision_status, "BINDING_MISMATCH")
        self.assertEqual(self.confirm(record)["status"], "BLOCKED")

    def test_kinematics_receipt_for_another_target(self):
        self.kinematics["target_state_hash"] = "b" * 64
        record = self.build()
        self.assertEqual(record.kinematics_status, "BINDING_MISMATCH")
        self.assertEqual(self.confirm(record)["status"], "BLOCKED")

    def test_collision_clearance_below_uncertainty(self):
        self.collision["minimum_collision_clearance"] = 0.001
        record = self.build()
        self.assertEqual(record.continuous_collision_status, "INSUFFICIENT_CLEARANCE_EVIDENCE")
        self.assertEqual(self.confirm(record)["status"], "BLOCKED")

    def test_missing_velocity_bounds(self):
        self.dynamics["joint_velocity_bounds"] = None
        record = self.build()
        self.assertEqual(record.dynamics_status, "BOUNDS_MISSING")
        self.assertIsNone(record.joint_velocity_bounds)
        self.assertEqual(self.confirm(record)["status"], "BLOCKED")

    def test_forged_non_fixture_passes_never_grant_movement(self):
        self.request["start_state"]["source"] = "archived_public_feedback"
        self.request["target_state"]["source"] = "scenario_config_target"
        start = canonical_sha256(self.request["start_state"])
        target = canonical_sha256(self.request["target_state"])
        self.kinematics.update(start_state_hash=start, target_state_hash=target)
        self.collision["start_state_hash"] = start
        self.dynamics["start_state_hash"] = start
        record = self.build()
        self.assertEqual(self.confirm(record)["status"], "BLOCKED")
        self.assertIn("trusted_live_issuer_unavailable", record.blocked_reasons)

    def test_self_hash_cannot_forge_authority(self):
        record = self.build().to_record()
        del record["certificate_id"]
        record["motion_permitted"] = True
        record["issuer_id"] = "untrusted_invented_live_issuer"
        record["certificate_id"] = canonical_sha256(record)
        self.assertEqual(self.confirm(record)["reason"], "unauthorized_issuer_or_motion_claim")

    def test_content_tamper_without_rehash_detected(self):
        record = self.build().to_record()
        record["minimum_collision_clearance"] = 1000
        self.assertEqual(self.confirm(record)["reason"], "certificate_content_hash_mismatch")

    def test_content_rehash_cannot_replace_bound_evidence(self):
        record = self.build().to_record()
        del record["certificate_id"]
        record["minimum_collision_clearance"] = 1000
        record["certificate_id"] = canonical_sha256(record)
        self.assertEqual(self.confirm(record)["reason"], "check_evidence_changed_or_missing")

    def test_version_change_rejects_even_when_rehashed(self):
        record = self.build().to_record()
        del record["certificate_id"]
        record["checker_version"] = "development-alternative"
        record["certificate_id"] = canonical_sha256(record)
        self.assertEqual(self.confirm(record)["reason"], "checker_version_or_code_changed")

    def test_policy_change_rejects_even_when_rehashed(self):
        record = self.build().to_record()
        del record["certificate_id"]
        record["policy_hash"] = "c" * 64
        record["certificate_id"] = canonical_sha256(record)
        self.assertEqual(self.confirm(record)["reason"], "checker_policy_changed")

    def test_roundtrip_json_and_documented_schema(self):
        record = json.loads(json.dumps(self.build().to_record(), allow_nan=False))
        documented = [field for group in SCHEMA_GROUPS for field in group["fields"]]
        self.assertEqual(set(documented), {field.name for field in fields(MotionCertificate)})
        self.assertEqual(len(documented), len(set(documented)))
        self.assertEqual(self.confirm(record)["status"], "NON_AUTHORIZING_FIXTURE_MATCH")

    def test_fresh_receipt_content_mutation_rejects(self):
        record = self.build()
        changed = deepcopy(self.collision)
        changed["new_external_annotation"] = "changed"
        result = verify(record, self.request, self.kinematics, changed, self.dynamics, now=2.1)
        self.assertEqual(result["reason"], "check_evidence_changed_or_missing")
        self.assertIs(result["motion_permitted"], False)


if __name__ == "__main__":
    unittest.main()
