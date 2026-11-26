"""Verify assembled visual tracking artifacts and close the isolated research release."""
import argparse
import csv
from pathlib import Path

from stage_archives import dump, jsonl, mount, need, now, protected, read, rows, sha

REQUIRED_REPORTS=(
    "P0_视觉输入与基线协议冻结.md","SIM-VT-TRACK-01_时序视觉跟踪与可靠性实验报告.md",
    "SIM-VT-TRACK-01_视觉质量指标与拒识分析.md","SIM-VT-TRACK-01_接触阶段视觉触觉共观测核查.md",
    "SIM-VT-TRACK-01_后续融合研究准入建议.md","复现说明.md",
)


def verify(root):
    need(mount(root)==read(root/"audit/storage.json"),"SSD changed")
    need(protected()==read(root/"audit/input_manifest_protection.json"),"Sealed source manifest changed")
    for n in REQUIRED_REPORTS:
        need((root/"reports"/n).is_file(),"Report missing "+n)
    pre=read(root/"audit/pre_run_tracking_freeze.json")
    p0=read(root/"audit/P0_input_receipt.json")
    seal=read(root/"audit/prediction_seal.json")
    need(seal["pre_evaluation"] and seal["execution_freeze_sha256"]==sha(root/"audit/pre_run_tracking_freeze.json") and
         seal["run_protocol_sha256"]==sha(root/"configs/tracking_experiments.json"),"Prediction freeze binding changed")
    expected={**pre["files_sha256"],**seal["files_sha256"]}
    figures=read(root/"figures/figure_manifest.json")
    need(len(figures["figures"])==4 and figures["generator_sha256"]==sha(root/"scripts/plot_tracking.py"),
         "Expected four traceable figures")
    for f in figures["figures"]:
        need(set(f["artifacts"])=={"png","pdf","numbers"},"PNG/PDF/numerical pair incomplete")
        for x in [*f["artifacts"].values(),*f["source_paths_and_sha256"]]:
            path,d=x["path"],x["sha256"]
            need(expected.setdefault(path,d)==d,"Conflicting file hashes")
    need(all(sha(root/rel)==value for rel,value in expected.items()),"Observation, prediction or plot hash differs")
    protocol=read(root/"configs/tracking_experiments.json")
    receipt=read(root/"evaluation/summary.json")
    need(receipt["frame_rows"]==924 and receipt["decision_rows"]==6135 and receipt["n_physical_sources_reused"]==3,
         "Unexpected sample count")
    main=receipt["trial_results"]["view_contact_01"]["methods"]
    stress=receipt["trial_results"]["view_clip_01"]["methods"]
    for m in ("V1","V2"):
        overlap=main[m]["decision_overlap"]["tracker_overlap_acquired_during_contact"]
        need(overlap["sum_s"]==1.78 and len(overlap["unique_regular_frame_ids"])==27 and
             main[m]["accurate_updates_after_last_detector"]==85 and
             stress[m]["frame_classification_counts"]["incorrectly_accepted_update"]==6 and
             all(not t["methods"][m]["rejection_reasons"] for t in receipt["trial_results"].values()),
             "Unexpected contact coverage or quality outcome")
    matched=[read(root/"predictions"/(t["trial"]+"_isolation.json")) for t in protocol["trials"]]
    need(sum(t["regular_input_rows"] for t in matched)==308 and
         all(t["non_observation_open_refused_in_diagnostic"] and t["event_only_rows_ingested"]==0 and
             t["supervision_assets_consulted"]==0 and t["other_non_observation_opens"]==0 for t in matched),
         "Input isolation evidence missing")
    needed=[("frozen_input_provenance","LOCKED", "audit/P0_input_receipt.json"),
            ("independent_regular_frame_scope","308_REGULAR_27_EVENT_EXCLUDED","configs/tracking_experiments.json"),
            ("prediction_boundary","SEALED_BEFORE_EVALUATION","audit/prediction_seal.json"),
            ("P1_P3_current_frame_update","85_POST_YOLO_ACCURATE_MAIN","evaluation/frame_metrics.csv"),
            ("P3_reliability","HOLD_6_STRESS_FALSE_ACCEPTANCES_EACH","evaluation/summary.json"),
            ("P4_contact_overlap","1_78_SECONDS_27_EXPOSURES_ONE_GROUP","evaluation/decision_timeline.csv"),
            ("plots","FOUR_PNG_PDF_WITH_NUMBERS","figures/figure_manifest.json"),
            ("formal_M0_M6","HOLD","reports/SIM-VT-TRACK-01_后续融合研究准入建议.md"),
            ("stop","COMPLETE_OFFLINE_NO_NEW_PHYSICS","reports/SIM-VT-TRACK-01_时序视觉跟踪与可靠性实验报告.md")]
    entries=[{"item":k,"status":s,"artifact":v,"sha256":sha(root/v)} for k,s,v in needed]
    with (root/"evidence_ledger.csv").open("x",newline="",encoding="utf-8") as f:
        w=csv.DictWriter(f,fieldnames=list(entries[0]))
        w.writeheader()
        w.writerows(entries)
    jsonl(root/"audit/decision_log.jsonl",[{**r,"recorded_utc":now()} for r in entries])
    lineage_path=root/"data_lineage.csv"
    with lineage_path.open("x",newline="",encoding="utf-8") as f:
        w=csv.writer(f)
        w.writerow(["trial_or_scope","frame_id","role","artifact","sha256","source_dependencies"])
        for r in p0["copied_observation_payloads"]:
            path,expected_sha=r["released"],r["sha256"]
            need(sha(root/path)==expected_sha,"Archived sensor copy changed")
            w.writerow([r["trial"],r["frame_id"],r["field"],path,expected_sha,r["archive_source"]])
        for entry in protocol["trials"]:
            name=entry["trial"]
            for p in rows(root/"predictions"/(name+".jsonl")):
                for label in ("prediction_mask","proposal_mask"):
                    if p[label]:
                        w.writerow([name,p["frame_id"],p["method"]+"_"+label,p[label],seal["files_sha256"][p[label]],
                                    f"datasets/derived/tracker_approved_index/{name}.jsonl | configs/tracking_frozen.json | scripts/tracking_algorithms.py | audit/prediction_seal.json"])
        for figure in figures["figures"]:
            for role,a in figure["artifacts"].items():
                w.writerow([figure["figure"],"",role,a["path"],a["sha256"],"figures/figure_manifest.json"])
    files={}
    for p in sorted(root.rglob("*")):
        need(not p.is_symlink(),"Unexpected output symlink")
        if p.is_file():
            files[p.relative_to(root).as_posix()]=sha(p)
    dump(root/"experiment_manifest.json",{
        "task":"SIM-VT-TRACK-01","status":"offline tracking prototype and reliability evidence completed",
        "sealed_utc":now(),"physical_groups_reused":3,"independent_contact_groups":1,
        "regular_archived_exposures":308,"excluded_event_only_images":27,"decoded_new_YOLO_calls":0,
        "new_mj_steps":0,"new_simulation_trials":0,"new_simulation_renders":0,"training":False,
        "hardware_connected":False,"archive_gate1":"BLOCKED_AT_GATE_1","carton_dynamic_admission":"NOT_ENTERED","formal_m0_m6":"HOLD",
        "visual_actual_online_delivery_measured":False,
        "reports":["reports/"+n for n in REQUIRED_REPORTS],"file_sha256":files})
    files["experiment_manifest.json"]=sha(root/"experiment_manifest.json")
    with (root/"SHA256SUMS").open("x",encoding="utf-8") as f:
        for rel,digest in sorted(files.items()):
            f.write(f"{digest}  {rel}\n")
    print(f"Sealed {len(files)} files.")


if __name__=="__main__":
    cli=argparse.ArgumentParser(description=__doc__)
    cli.add_argument("--root",required=True,type=Path)
    verify(cli.parse_args().root)
