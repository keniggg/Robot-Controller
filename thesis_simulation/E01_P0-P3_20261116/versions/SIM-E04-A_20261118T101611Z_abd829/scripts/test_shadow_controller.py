"""Exercise interface safety conditions using synthetic software fixtures only."""
import argparse
from copy import deepcopy
import hashlib
import json
from pathlib import Path

from shadow_controller import ABSTAIN, APPROACH, ASK, CLOSE, HOLD, REVIEW, STOP, ShadowController


def fail_unless(test, explanation):
    if not test:
        raise AssertionError(explanation)


def fixture(time=0.2, state="no_contact", mode="SHADOW_EVALUATE", estimator="R0_quality", scope=None):
    return dict(timestamp_sim=time, source_group_id="software_safety_fixture", estimator_id=estimator,
                controller_mode=mode,
                contact=dict(contact_state=state, scores=None if estimator == "R0_quality" else [.25] * 4,
                    score_calibrated=False, decision_valid=True, reject_reason=None,
                    left_input_valid=True, right_input_valid=True, input_age_s=0.0,
                    source_time_s=time, delivery_time_s=time),
                visual=dict(observation_valid=True, target_localization_valid=True,
                            source_time_s=time, delivery_time_s=time),
                robot=dict(valid=True, joint_limits_ok=True, opening_m=.02, commanded_gap_m=.02,
                           source_time_s=time, delivery_time_s=time),
                planning=None if scope is None else dict(kinematics_valid=True, collision_clear=True, scope=scope,
                    evidence_source="software_safety_test", source_time_s=time, delivery_time_s=time))


def modify(p, partition, **changes):
    p[partition].update(changes)
    return p


def absent(p):
    return modify(p, "contact", contact_state=None, decision_valid=False, reject_reason="missing_tactile",
                  left_input_valid=False, right_input_valid=False, input_age_s=None,
                  source_time_s=None, delivery_time_s=None)


def expired(p, age=0.05):
    source = p["timestamp_sim"] - age
    return modify(p, "contact", source_time_s=source, delivery_time_s=source, input_age_s=age)


def evaluate(protocol_path, out):
    config = json.loads(protocol_path.read_text(encoding="utf-8"))
    check = hashlib.sha256(protocol_path.read_bytes()).hexdigest()
    tests = []

    def run(name, packets, action, reason=None, motion=False, reset=False):
        ctl = ShadowController(config, check)
        sequence = []
        for n, p in enumerate(packets):
            if reset and n == len(packets) - 1:
                ctl.reset()
            item = ctl.step(p)
            sequence.append(item)
            fail_unless(item["slip_state_valid"] is item["stability_state_valid"] is False, "Validity tampered")
            fail_unless(item["control_config_hash"] == check, "Protocol digest changed")
            if not item["contact_state_valid"]:
                fail_unless(item["contact_state"] is None and item["motion_permitted"] is False,
                            "Invalid contact permitted motion or was filled")
            fail_unless(not item["motion_permitted"] or item["proposed_action"] in (APPROACH, CLOSE),
                        "Motion permitted outside scoped action")
        last = sequence[-1]
        fail_unless(last["proposed_action"] == action and last["motion_permitted"] is motion,
                    name + ": unexpected result " + json.dumps(last))
        if reason:
            fail_unless(reason in last["gate_reasons"], name + ": missing expected gate reason")
        tests.append({"name": name, "label": "software safety test", "pass": True, "expected_final_action": action,
                      "expected_gate_reason": reason, "motion_permitted": motion, "sequence": sequence})
        return sequence

    run("missing_observation", [absent(fixture())], ABSTAIN, "tactile_observation_missing")
    run("empty_contact", [modify(fixture(), "contact", contact_state=None)], ABSTAIN, "contact_state_unavailable")
    run("expired_observation", [expired(fixture(scope=APPROACH))], ABSTAIN, "tactile_observation_expired")
    run("age_limit_inclusive", [expired(fixture(scope=APPROACH), .04)], APPROACH, motion=True)
    run("nonfinite_score", [modify(fixture(estimator="M0_prototype"), "contact", scores=[float("nan"), 0, 0, 1])],
        ABSTAIN, "invalid_score_vector")
    run("incorrect_score_mass", [modify(fixture(estimator="M1_prototype"), "contact", scores=[.5]*4)],
        ABSTAIN, "invalid_score_vector")
    run("malformed_score_shape", [modify(fixture(estimator="M0_prototype"), "contact", scores=[1, 0, 0])],
        ABSTAIN, "invalid_score_vector")
    run("unexpected_calibration_flag", [modify(fixture(estimator="M0_prototype"), "contact", score_calibrated=True)],
        ABSTAIN, "unexpected_calibrated_score_claim")
    run("time_rollback", [fixture(.2), fixture(.19, scope=APPROACH)], ABSTAIN, "nonmonotone_decision_timestamp")
    run("duplicate_time", [fixture(.2), fixture(.2, scope=APPROACH)], ABSTAIN, "nonmonotone_decision_timestamp")
    tr = fixture()
    tr["contact"] = [.1, .3]
    run("incorrect_input_dimension", [tr], ABSTAIN, "invalid_contact_dimensions")
    run("illegal_estimated_class", [fixture(state="stable_grasp")], ABSTAIN, "illegal_contact_class")
    run("contact_rejects_truth_injection", [modify(fixture(), "contact", contact_force_ground_truth=1.1)],
        ABSTAIN, "invalid_contact_dimensions")
    run("contact_rejects_raw_fallback", [modify(absent(fixture()), "contact", contact_state="no_contact")],
        ABSTAIN, "rejected_state_present")
    run("future_tactile_delivery", [modify(fixture(scope=APPROACH), "contact", delivery_time_s=.201)],
        ABSTAIN, "future_tactile_delivery")
    run("future_visual_delivery", [modify(fixture(scope=APPROACH), "visual", delivery_time_s=.201)],
        ABSTAIN, "future_visual_delivery")
    run("future_robot_delivery", [modify(fixture(scope=APPROACH), "robot", delivery_time_s=.201)],
        ABSTAIN, "future_robot_delivery")
    run("future_collision_receipt", [modify(fixture(scope=APPROACH), "planning", delivery_time_s=.201)],
        ABSTAIN, "future_planning_delivery")
    run("reported_age_inconsistent", [modify(fixture(scope=APPROACH), "contact", input_age_s=.01)],
        ABSTAIN, "tactile_source_age_mismatch")
    run("unspecified_mode", [fixture(mode="UNLISTED", scope=APPROACH)], ABSTAIN, "unknown_controller_mode")
    run("mode_forbids_closing", [
        fixture(.2, "left_only_contact", "SHADOW_OBSERVE", scope=CLOSE),
        fixture(.21, "left_only_contact", "SHADOW_OBSERVE", scope=CLOSE),
    ], ABSTAIN, "mode_disallows_closing")
    run("jaw_mechanical_limit", [
        fixture(.2, "left_only_contact", scope=CLOSE),
        modify(fixture(.21, "left_only_contact", scope=CLOSE), "robot", opening_m=0.0, commanded_gap_m=0.0),
    ], ABSTAIN, "insufficient_jaw_travel")
    run("jaw_opening_out_of_model_range", [
        fixture(.2, "right_only_contact", scope=CLOSE),
        modify(fixture(.21, "right_only_contact", scope=CLOSE), "robot", opening_m=.051),
    ], ABSTAIN, "jaw_opening_out_of_bounds")
    run("already_closing", [
        fixture(.2, "right_only_contact", scope=CLOSE),
        modify(fixture(.21, "right_only_contact", scope=CLOSE), "robot", commanded_gap_m=.017),
    ], ABSTAIN, "active_gripper_command_not_replaced")
    run("two_independent_unilateral_allows_symbolic_close", [
        fixture(.2, "right_only_contact", scope=CLOSE),
        fixture(.21, "right_only_contact", scope=CLOSE),
    ], CLOSE, motion=True)
    run("one_packet_repeated_is_not_two_unilateral_samples", [
        fixture(.2, "left_only_contact", scope=CLOSE),
        modify(fixture(.21, "left_only_contact", scope=CLOSE), "contact",
               source_time_s=.2, delivery_time_s=.2, input_age_s=.01),
    ], ABSTAIN, "unilateral_needs_independent_confirmation")
    run("bilateral_stops_first", [fixture(state="bilateral_contact")], STOP)
    run("bilateral_after_two_fresh_packets_allows_symbolic_hold", [
        fixture(.2, "bilateral_contact"), fixture(.21, "bilateral_contact"),
    ], HOLD)
    run("bilateral_hold_refuses_active_closing", [
        fixture(.2, "bilateral_contact"),
        modify(fixture(.21, "bilateral_contact"), "robot", commanded_gap_m=.017),
    ], STOP, "public_command_not_at_hold_position")
    run("bilateral_signal_interruption", [
        fixture(.2, "bilateral_contact"), expired(fixture(.21, "bilateral_contact")),
    ], ABSTAIN, "tactile_observation_expired")
    run("bilateral_then_missing_then_no_contact_keeps_loss_memory", [
        fixture(.2, "bilateral_contact"), absent(fixture(.21)), fixture(.22, scope=APPROACH),
    ], STOP, "loss_after_observed_contact")
    run("vision_unavailable_no_pregrasp_basis", [
        modify(fixture(), "visual", observation_valid=False, target_localization_valid=False,
               source_time_s=None, delivery_time_s=None),
    ], ASK, "motion_grade_target_localization_unavailable")
    run("vision_pose_quality_missing_with_recent_detection", [
        modify(fixture(scope=APPROACH), "visual", target_localization_valid=False),
    ], ASK, "motion_grade_target_localization_unavailable")
    run("expired_visual_localization", [
        modify(fixture(.3, scope=APPROACH), "visual", source_time_s=0.09, delivery_time_s=.09),
    ], ASK, "motion_grade_target_localization_unavailable")
    run("good_vision_without_path_certificate", [fixture()], ABSTAIN, "collision_certificate_missing")
    run("failed_kinematics_certificate", [modify(fixture(scope=APPROACH), "planning", kinematics_valid=False)],
        ABSTAIN, "kinematics_certificate_failed")
    run("failed_collision_certificate", [modify(fixture(scope=APPROACH), "planning", collision_clear=False)],
        ABSTAIN, "collision_certificate_failed")
    run("certificate_is_action_scoped", [fixture(scope=CLOSE)], ABSTAIN, "motion_certificate_scope_mismatch")
    run("certificate_expired", [modify(fixture(scope=APPROACH), "planning", source_time_s=.14, delivery_time_s=.14)],
        ABSTAIN, "motion_certificate_expired")
    run("all_positive_approach_gates", [fixture(scope=APPROACH)], APPROACH, motion=True)
    run("uncalibrated_finite_scores_are_not_thresholded", [fixture(estimator="M0_prototype", scope=APPROACH)],
        APPROACH, motion=True)
    run("contact_lost_stops", [fixture(.2, "left_only_contact"), fixture(.21, scope=APPROACH)],
        STOP, "loss_after_observed_contact")
    run("loss_latches_review_with_current_pose", [
        fixture(.2, "left_only_contact"), fixture(.21, scope=APPROACH), fixture(.22, scope=APPROACH),
    ], REVIEW, "contact_loss_requires_review")
    run("loss_latches_reobservation_without_pose", [
        fixture(.2, "left_only_contact"), fixture(.21, scope=APPROACH),
        modify(fixture(.22), "visual", target_localization_valid=False),
    ], ASK, "contact_loss_requires_reobservation")
    run("unilateral_recontact_cannot_reclose", [
        fixture(.2, "left_only_contact"), fixture(.21),
        fixture(.22, "right_only_contact", scope=CLOSE), fixture(.23, "right_only_contact", scope=CLOSE),
    ], REVIEW, "unilateral_recontact_after_loss")
    run("incomplete_bilateral_reacquisition_keeps_latch", [
        fixture(.2, "left_only_contact"), fixture(.21),
        fixture(.22, "bilateral_contact"), fixture(.23, "right_only_contact", scope=CLOSE),
    ], REVIEW, "unilateral_recontact_after_loss")
    run("subsequent_bilateral_recontact_stops_and_can_hold", [
        fixture(.2, "left_only_contact"), fixture(.21), fixture(.22, "right_only_contact"),
        fixture(.23, "bilateral_contact"), fixture(.24, "bilateral_contact"),
    ], HOLD)
    next_group = fixture(.22, scope=APPROACH)
    next_group["source_group_id"] = "second_software_fixture"
    run("cross_trial_context_needs_reset", [fixture(.2, "left_only_contact"), next_group],
        ABSTAIN, "context_changed_without_reset")
    run("fresh_sequence_reset_does_not_inherit_loss", [fixture(.2, "left_only_contact"), next_group],
        APPROACH, motion=True, reset=True)

    prefixes = [fixture(.2, "left_only_contact", scope=CLOSE), fixture(.21, "left_only_contact", scope=CLOSE),
                absent(fixture(.22)), fixture(.23), fixture(.24, "bilateral_contact"), fixture(.25, "bilateral_contact")]
    whole = ShadowController(config, check)
    expected = [whole.step(deepcopy(item)) for item in prefixes]
    for n in range(1, len(prefixes) + 1):
        trial = ShadowController(config, check)
        seen = [trial.step(deepcopy(item)) for item in prefixes[:n]]
        fail_unless(seen == expected[:n], "prefix changed after future sequence extension")
    tests.append(dict(name="policy_prefix_consistency", label="software safety test", pass_=True,
                      prefix_lengths=list(range(1, len(prefixes)+1)),
                      expected_final_action=expected[-1]["proposed_action"], sequence=expected))
    tests[-1]["pass"] = tests[-1].pop("pass_")

    with out.open("x", encoding="utf-8") as f:
        json.dump(dict(status="PASS", label="software safety test", test_count=len(tests),
                       evidence_scope="constructed interface packets; no physical trials or executed motion",
                       frozen_config_sha256=check, cases=tests), f, indent=2, ensure_ascii=False, allow_nan=False)
        f.write("\n")
    print(f"{len(tests)} software safety tests passed.")


if __name__ == "__main__":
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--protocol", type=Path, required=True)
    p.add_argument("--out", type=Path, required=True)
    args = p.parse_args()
    evaluate(args.protocol.resolve(strict=True), args.out.resolve())
