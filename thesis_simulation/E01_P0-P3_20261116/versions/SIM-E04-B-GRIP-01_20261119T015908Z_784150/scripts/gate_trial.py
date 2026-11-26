"""Check independent recomputation and the trial-specific consent gate."""
import argparse
import json
from pathlib import Path

from grip_release import BASE, dump, load, require, sha
from eval_grip01 import evaluate


def rows(path):
    with path.open(encoding="utf-8") as handle:
        for line in handle:
            yield json.loads(line)


def verify(root, trial):
    evaluation = evaluate(root, trial)
    dump(root / "evaluation" / (trial + ".json"), evaluation)
    grasp = root / "runs" / trial / "physics"
    offline = root / "evaluation" / ("offline_" + trial) / "online_offline_match.json"
    replay = load(offline) if offline.is_file() else {}
    checks = {"offline_agrees": replay.get("status") == "PASS",
              "independent_physical_evaluator": evaluation["verdict"] == "PASS"}
    runtime = evaluation.get("runtime_summary") or {}
    summary = runtime.get("stop_contract") or {}
    checks["all_observed_steps_from_same_run"] = (
        bool(runtime) and runtime.get("run_id") == evaluation.get("run_id")
        and summary["last_feedback_step"] == evaluation["physical_steps"] == 4000
        and summary["pending_step"] is None
    )
    checks["scope_limits"] = (
        bool(runtime) and runtime.get("private_raw_contact_made_available_to_controller") is False
        and runtime.get("independent_full_scene_permit") == "BLOCKED"
        and summary.get("old_curve_resumed_count") == 0
    )
    path = grasp / "round_00/trajectory.jsonl"
    details = {}
    if path.is_file():
        if trial == "G0":
            archived = BASE / "native_runs/fixed_close/physics/round_00/trajectory.jsonl"
            comparable = ("joint_qpos", "joint_qvel", "ctrl", "aperture_m", "contact_pairs")
            matching = sum(all(left["measurement"][k] == right["measurement"][k] for k in comparable)
                           for left, right in zip(rows(path), rows(archived)))
            details["exact_g0_original_reuse_matches"] = matching
            checks["exact_g0_original_physics"] = matching == 4000
            checks["shadow_zero_intervention"] = (summary.get("stop_latched") is False
                                                  and not evaluation.get("receipts", {}).get("request"))
        else:
            begin = (evaluation.get("receipts") or {}).get("first_write")
            if begin:
                step = begin["next_integration_step"]
                no_stop_trace = root / "runs/G0/physics/round_00/trajectory.jsonl"
                old = next(row["measurement"]["ctrl"] for row in rows(no_stop_trace)
                           if row["real_mj_step_calls"] == step)
                actual = next(row["measurement"]["ctrl"] for row in rows(path)
                              if row["real_mj_step_calls"] == step)
                details["same_step_comparison_vs_g0"] = {"integrated_step": step, "before": old, "with_stop": actual,
                                                        "distal_gap_difference_m": (actual[-1]-actual[-2])-(old[-1]-old[-2])}
                checks["reference_really_differs_from_uninterrupted_closure"] = (
                    actual[:6] == old[:6] and actual[-1] - actual[-2] > old[-1] - old[-2]
                )
            else:
                checks["reference_really_differs_from_uninterrupted_closure"] = False
            origin = evaluation.get("request_origin") or {}
            obs = list(rows(grasp / "research/online_decisions.jsonl"))
            permitted = [r for r in obs if r["phase"] == "finger_closing"
                         and r["advice"]["action_permitted"] is True
                         and r["advice"]["proposed_action"] == "STOP_CLOSING"]
            if trial == "G1":
                checks["prespecified_contact_free_trigger"] = (
                    origin.get("cause") == "predeclared_contact_free_interface_trial" and origin.get("step") == 500
                )
            elif trial in ("G2", "G3"):
                checks["first_frozen_r0_e04_stop"] = (
                    bool(permitted) and origin.get("cause") == "R0_E04_STOP_CLOSING"
                    and origin.get("step") == permitted[0]["clock"]["decision_step"]
                )
                if trial == "G3":
                    actual_clock = origin.get("clocks") or {}
                    checks["assumed_30ms_source_to_delivery"] = (
                        actual_clock.get("source_step") is not None
                        and actual_clock["delivery_step"] - actual_clock["source_step"] == 15
                    )
            else:
                fault = evaluation.get("fault_latch_recovery_events") or []
                expiry = [r for r in obs if r["phase"] == "finger_closing" and r["status"] == "expired"]
                checks["expired_while_original_closure_active"] = (
                    bool(expiry) and expiry[0]["clock"]["decision_step"] == origin.get("step")
                    and origin.get("cause") == "supervisory_tactile_expired"
                    and origin.get("advice") == "ABSTAIN_UNSAFE"
                )
                checks["recover_without_resume"] = (
                    any(item["event"] == "observation_recovered_while_latched" for item in fault)
                    and summary.get("stop_latched") is True
                    and (evaluation.get("metrics") or {}).get("original_hold_phase_covers_all_written_steps") is True
                )
    gates = {"trial_id": trial, "passed": all(checks.values()), "checks": checks, "details": details,
             "evaluation_sha256": sha(root / "evaluation" / (trial + ".json")),
             "offline_match_sha256": sha(offline) if offline.is_file() else None}
    dump(root / "evaluation" / (trial + "_gate.json"), gates)
    print(trial, gates["passed"], checks, flush=True)
    return gates["passed"]


if __name__ == "__main__":
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--root", required=True, type=Path)
    p.add_argument("--trial", required=True)
    a = p.parse_args()
    require(verify(a.root.resolve(strict=True), a.trial), "Trial evidence does not pass")
