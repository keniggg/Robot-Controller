"""Cross-check independently derived event tables, then record the stop and seal."""
import argparse
import csv
from pathlib import Path

from audit_prior import (archives, csv_write, dump, jsonl, need, now, read, rows, sha, storage)


def match(root):
    a=read(root/"results/prior_coverage_summary.json")
    independent=read(root/"audit/independent_audit.json")
    b=independent["summary"]
    compared={"native_exposures":"original_exposures","quality_passing_delivered_exposures":"quality_pass_exposures",
              "contact_quality_passing_exposures":"quality_pass_exposures_sim_contact","archived_decisions":"decision_rows",
              "archived_contact_decisions":"contact_decision_rows","physical_source_groups_with_contact":"any_physical_contact",
              "contact_decisions_with_diagnostic_eligible_prior":"fresh_prior_contact_decisions"}
    need(all(a[k]==b[v] for k,v in compared.items()),"Independent coverage mismatch")
    registry={g["source_group"]:g for g in independent["groups"]}
    with (root/"results/source_group_reconciliation.csv").open(newline="",encoding="utf-8") as f:
        group_rows=list(csv.DictReader(f))
    need(len(registry)==len(group_rows)==11,"Independent group membership mismatch")
    events=rows(root/"datasets/anchor_event_timeline.jsonl")
    by_group={(e["source_group"],e["event"]):e for e in events}
    anchors={"first_physical_contact":"physical_contact","first_valid_nonzero_tactile_sample":"nonzero_tactile_acquisition",
             "first_valid_nonzero_tactile_delivery":"nonzero_tactile_delivery",
             "first_archived_decision_referencing_tactile":"decision_using_exact_sample"}
    for g in group_rows:
        i=registry[g["source_group"]]
        need(int(g["archived_decisions"])==i["decision_rows"] and int(g["native_exposures"])==i["original_exposures"],
             "Independent group count mismatch")
        for event,key in anchors.items():
            r=by_group[g["source_group"],event]
            need(r["anchor_step"]==i["event_steps"][key],"Independent event step differs")
            found=r["latest_delivered_quality_prediction"]
            original=i["prior"][key]
            need((found is None)==(original is None),"Independent prior existence differs")
            if found:
                need(all(found[k]==original[k] for k in ("frame_id","source_step","delivery_step","age_s")),
                     "Independent prior timing differs")
    need(len(by_group)==len(events)==55,"Missing or duplicate event anchor")
    finding=read(root/"audit/independent_error_reference_audit.json")["findings"]
    need(not finding["independent_same_quantity_contact_time_prior_error_reference_found"] and
         not finding["predeclared_task_localization_error_tolerance_found"],"Error-reference scope differs")
    for key in ("new_inference_calls","new_rendered_frames","new_training_calls","new_mj_steps","new_dynamic_trials"):
        need(a[key]==0,"Audited scope changed "+key)
    dump(root/"audit/independent_comparison_receipt.json",{"status":"PASS","groups":11,"archived_event_anchors_crosschecked":44,
        "extracted_event_rows":55,"totals_crosschecked":list(compared),
        "independent_input_sha256":sha(root/"audit/independent_audit.json"),
        "prior_coverage_sha256":sha(root/"results/prior_coverage_summary.json")})
    return a


def close(root):
    need(storage(root)==read(root/"audit/storage.json"),"SSD mount changed")
    need(archives()==read(root/"audit/archive_manifests_start.json"),"An old archive manifest changed")
    summary=match(root)
    records=[
        ("source_cohort","11_NOMINAL_GROUPS","configs/archived_prior_audit_scope.json"),
        ("input_readback","SHA256_VERIFIED","audit/source_lineage.json"),
        ("exposures_decisions_and_group_audit","PASS_ARCHIVED_ONLY","audit/independent_comparison_receipt.json"),
        ("prior_event_ledger","55_EVENTS_WITH_NULL_ANCHORS","datasets/anchor_event_timeline.jsonl"),
        ("per_source_prior_decision","8_REJECT_3_INSUFFICIENT","results/source_group_reconciliation.csv"),
        ("contact_decision_coverage","0_ELIGIBLE_1624_AUDITED","results/contact_decision_prior_coverage.csv"),
        ("independent_error_accuracy_checks","NOT_APPLICABLE_ZERO_ELIGIBLE","audit/independent_error_reference_audit.json"),
        ("ranges_thresholds_and_latency","ARCHIVED_DIAGNOSTIC_ONLY","results/prior_coverage_summary.json"),
        ("original_gate_1","BLOCKED_AT_GATE_1","results/prior_coverage_summary.json"),
        ("carton_dynamic_admission","NOT_ENTERED","results/prior_coverage_summary.json"),
        ("formal_M0_M6","HOLD","results/prior_coverage_summary.json"),
        ("stop","AUDIT_COMPLETE_0_MJ_STEPS_0_TRIALS","results/prior_coverage_summary.json"),
    ]
    ledger=[{"item":item,"status":status,"artifact":path,"sha256":sha(root/path)} for item,status,path in records]
    csv_write(root/"evidence_ledger.csv",ledger)
    jsonl(root/"audit/decision_log.jsonl",[{**r,"recorded_utc":now()} for r in ledger])
    files={}
    for p in sorted(root.rglob("*")):
        need(not p.is_symlink(),"Unexpected symlink")
        if p.is_file():
            files[p.relative_to(root).as_posix()]=sha(p)
    dump(root/"experiment_manifest.json",{
        "task":"SIM-E03-B-VT-01 archived precontact vision prior audit","scope":"no inference, render, training or integration",
        "sealed_utc":now(),"archived_input_manifests_verified":archives(),"summary":summary,
        "decisions":"audit/decision_log.jsonl","evidence":"evidence_ledger.csv","files_sha256":files})
    files["experiment_manifest.json"]=sha(root/"experiment_manifest.json")
    with (root/"SHA256SUMS").open("x",encoding="utf-8") as f:
        for k,digest in sorted(files.items()):
            f.write(digest+"  "+k+"\n")
    print("Sealed",len(files),"files")


if __name__=="__main__":
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("--root",type=Path,required=True)
    close(p.parse_args().root)
