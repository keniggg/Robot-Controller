"""Record a failed visual gate only after inspecting the full static fallback."""
import argparse
import csv
from pathlib import Path

from screen_contact import BASELINE, check, dump, load, sha, stamp


def record(root):
    archive = load(root/"results/archived_screen_summary.json")
    render = load(root/"datasets/static_screen/static_render_receipt.json")
    frozen_config = root/"configs/gate1_static_candidates.json"
    static = load(root/"datasets/static_screen/inference/static_screen_summary.json")
    check(archive["controls_pass"] and archive["inference_errors"] == 0 and not archive["gate1_archive_pass"],
          "Archive control passed and Gate 1 archive needs fallback")
    check(render["candidate_config_sha256"]==sha(frozen_config) and render["actual_mj_step_calls"]==0 and
          render["new_dynamic_trials"]==0 and render["applied_physical_state_checks"]==3,
          "Incomplete static guards")
    check(static["actual_new_inferences"]==3 and static["inference_errors"]==0 and not static["static_gate_pass"] and
          len(static["usable_contact_frames"])<2, "Fallback incomplete or potentially admissible; require human-readable gate evidence")
    baseline=[("carton_dimensions","p3_native_plan_carton_dimensions.json"),
              ("scene_ownership","p3_native_plan_ownership.json"),
              ("compile_checkpoint_binding","p3_native_compile_guard.json"),
              ("r27_reference","p3_native_plan_r27_reference.json")]
    prior=[]
    for name,path in baseline:
        p=BASELINE/"audit"/path
        prior.append({"kind":name,"is_current_trial_proof":False,"path":str(p),"sha256":sha(p)})
    dump(root/"audit/carton_motion_admission.json",{
        "status":"NOT_ENTERED","reason":"first gate did not establish an eligible repeated contact-phase visual candidate",
        "new_carton_plan_executed":False,"trajectory_quota_frozen":False,"stop_watchdog_override":False,
        "historical_receipts":prior,
        "historical_limits_not_current_admission":{
            "temporary_primitive_dimensions_mm":[5,40],"carton_long_axis_mm":78.4,
            "r27_reference_checkpoint_matches_carton_model":False},
        "new_dynamic_trials":0,"new_mj_steps":0})
    result={"status":"BLOCKED_AT_GATE_1","gate_1":"BLOCKED","gate_2":"NOT_ENTERED","dynamic_trial":"NOT_RUN",
            "reason":"no pair of consecutive contact-phase exposures with a target-matched accepted frozen prediction and usable predicted-region depth",
            "archive_contact_valid_prediction_ids":archive["usable_contact_frame_ids"],
            "static_contact_valid_prediction_ids":static["usable_contact_frames"],"new_separately_counted_offline_detector_calls":14,
            "archived_scheduled_contact_misses_preserved":82,"new_dynamic_trials":0,"new_mj_steps":0,
            "actual_online_sensor_delivery_verified":False,"actual_online_estimator_use_verified":False,
            "formal_m0_m6":"HOLD"}
    ledger=[
        ("archived_baseline","PASS","audit/archived_baseline_reverification.json","archived timing and baseline guards"),
        ("prior_miss_custody","82_PRESERVED","audit/archived_contact_misses_82.csv","archived detector ledger"),
        ("gate_1_preset_archived","FROZEN","configs/screen_contact_frozen.json","preselected archived frames"),
        ("gate_1_archive_predictions","EVALUATED","datasets/archived_screen/predictions.jsonl","offline real inference"),
        ("gate_1_archive_evaluation","NO_MATCHED_CONTACT_PREDICTION","datasets/supervision/archived_screen_evaluation.csv","offline evaluation"),
        ("gate_1_preset_static","FROZEN","configs/gate1_static_candidates.json","preselected reachable archived wrist states"),
        ("gate_1_historical_state_guards","PASS_STATIC_ONLY","datasets/static_screen/static_render_receipt.json","three static original checks"),
        ("gate_1_static_vision","NO_REPEATED_MATCHED_PREDICTION","datasets/static_screen/inference/static_screen_summary.json","offline real inference"),
        ("gate_2_carton_motion_guard","NOT_ENTERED","audit/carton_motion_admission.json","prior receipts and current gate decision"),
        ("gate_3_dynamic_trial","NOT_RUN","results/coobservation_status.json","zero trial count and zero integration steps"),
    ]
    dump(root/"results/coobservation_status.json",result)
    with (root/"evidence_ledger.csv").open("x",newline="",encoding="utf-8") as f:
        writer=csv.writer(f)
        writer.writerow(["evidence_id","status","artifact","sha256","scope"])
        for label,status,path,scope in ledger:
            writer.writerow([label,status,path,sha(root/path),scope])
    import json
    with (root/"audit/decision_log.jsonl").open("x",encoding="utf-8") as fd:
        for k,s,e in (
            ("baseline","PASS","audit/archived_baseline_reverification.json"),
            ("gate_1_archive","NO_ELIGIBLE_PAIR","results/archived_screen_summary.json"),
            ("gate_1_static","NO_ELIGIBLE_PAIR","datasets/static_screen/inference/static_screen_summary.json"),
            ("gate_1","BLOCKED","results/coobservation_status.json"),
            ("gate_2","NOT_ENTERED","audit/carton_motion_admission.json"),
            ("dynamic_trial","NOT_RUN","results/coobservation_status.json"),
            ("formal_m0_m6","HOLD","results/coobservation_status.json"),
        ):
            fd.write(json.dumps({"decision":k,"status":s,"recorded_at_utc":stamp(),"evidence":e,
                                 "evidence_sha256":sha(root/e)},ensure_ascii=False)+"\n")


if __name__=="__main__":
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("--root",type=Path,required=True)
    record(p.parse_args().root)
