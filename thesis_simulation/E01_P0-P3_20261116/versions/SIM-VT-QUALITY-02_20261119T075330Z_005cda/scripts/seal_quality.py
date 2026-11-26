"""Verify the science/asset manifests and seal the SIM-VT-QUALITY-02 release."""
import argparse
import csv
import json
from pathlib import Path

from replay_quality import TRACK, dump, load, mount, need, now, protected, rows, sha

REPORTS = (
    "P0_误接受与可观测性缺口审计.md",
    "SIM-VT-QUALITY-02_视觉覆盖质量与拒识验收报告.md",
    "SIM-VT-QUALITY-02_重新显露风险证据分析.md",
    "SIM-VT-QUALITY-02_选择性风险与覆盖率评价.md",
    "SIM-VT-QUALITY-02_后续独立工况补证协议.md",
    "复现说明.md",
)


def seal(root):
    need(mount(root)==load(root/"audit/storage.json"),"SSD mount identity changed")
    need(protected()==load(root/"audit/immutable_archive_protection.json"),"An archived input manifest changed")
    gate=load(root/"audit/online_decision_seal.json")
    eval_source=load(root/"evaluation/evaluation_input_lineage.json")
    review=load(root/"audit/independent_outcome_qa.json")
    pre=load(root/"audit/online_preselection.json")
    cfg=load(root/"configs/quality_protocol.json")
    need(gate["pre_evaluation"] and not gate["supervision_loaded"] and gate["all_writers_exited"] and
         gate["preselection_sha256"]==sha(root/"audit/online_preselection.json") and
         eval_source["online_seal_sha256"]==sha(root/"audit/online_decision_seal.json") and
         gate["config_sha256"]==eval_source["config_sha256"]==sha(root/"configs/quality_protocol.json"),
         "Online/offline boundary verification failed")
    need(review["status"]=="independent cross-check passed" and review["untouched_independent_test_groups"]==0,
         "Independent audit disagrees with seen-source scope")
    need(all(sha(root/d)==h for d,h in gate["files_sha256"].items()),"Sealed observation output changed")
    need(all(sha(root/d)==h for d,h in pre["this_release_pre_run_hashes"].items()),"Frozen gate code/config changed")
    for report in REPORTS:
        need((root/"reports"/report).is_file(),"Missing report "+report)
    fig=load(root/"figures/figure_manifest.json")
    need(len(fig["figures"])==4 and fig["generator_sha256"]==sha(root/"scripts/plot_quality.py"),
         "Missing four figures with exact code")
    for f in fig["figures"]:
        need(set(f["artifacts"])=={"pdf","png","numbers"},"Figure outputs missing")
        need(all(sha(root/x["path"])==x["sha256"] for x in [*f["artifacts"].values(),*f["source_paths_and_sha256"]]),
             "Figure dependencies differ")
    summary=load(root/"evaluation/summary.json")
    need(summary["distinct_source_exposures"]==308 and summary["method_policy_frame_rows"]==2464 and
         summary["method_policy_decision_rows"]==16360, "Different frozen exposure or clock roster")
    stats={(r["method"],r["policy"]):r for r in summary["policy_summary"] if r["scope"]=="tracker_updates_only"}
    for m in cfg["methods"]:
        one=stats[m,"Q1"]
        a=stats[m,"Q-age"]
        zero=stats[m,"Q0"]
        need((one["accepted_count"],one["false_accept"],one["correct_reject"],one["false_reject"],
              one["contact_usable_retained_exposures"],one["uncertain_count"])==(242,0,6,3,27,0) and
             (a["accepted_count"],a["false_reject"],a["contact_usable_retained_exposures"])==(121,124,0)
             and zero["false_accept"]==6, "Science counts not as audited")
    records=[
        ("source_binding","TRACK01_EXACT_SHA256","audit/independent_track_source_verification.json"),
        ("thresholds_and_controls","FROZEN_ONCE_DEVELOPMENT_CASE","audit/online_preselection.json"),
        ("observation_quality_separation","SEALED_BEFORE_GT","audit/online_decision_seal.json"),
        ("coverage_mechanism","RIGHT_EDGE_AND_CUMULATIVE_UNDERCOVERAGE","evaluation/p0_mechanism.csv"),
        ("q1_selection","6_CORRECT_3_FALSE_REJECTS_PER_METHOD","evaluation/policy_summary.csv"),
        ("actual_recovery","GENUINE_YOLO_ANCHOR_ONLY","evaluation/transition_episodes.csv"),
        ("contact_group","27_EXPOSURES_1_78_SECONDS","evaluation/contact_overlap_summary.csv"),
        ("independent_qa","PASS_ARCHIVED_ONLY","audit/independent_outcome_qa.json"),
        ("plots","PNG_PDF_NUMBERS_4_FIGURES","figures/figure_manifest.json"),
        ("next_physical_sources","6_MINIMUM_COVERAGE_TARGET","reports/SIM-VT-QUALITY-02_后续独立工况补证协议.md"),
        ("formal_m0_m6","HOLD","reports/SIM-VT-QUALITY-02_视觉覆盖质量与拒识验收报告.md"),
        ("stop","OFFLINE_COMPLETE_NO_NEW_TRIALS","configs/quality_protocol.json"),
    ]
    items=[{"item":n,"status":s,"artifact":p,"sha256":sha(root/p)} for n,s,p in records]
    with (root/"evidence_ledger.csv").open("x",newline="",encoding="utf-8") as stream:
        w=csv.DictWriter(stream,fieldnames=list(items[0]));w.writeheader();w.writerows(items)
    with (root/"audit/decision_log.jsonl").open("x",encoding="utf-8") as stream:
        for r in items:
            stream.write(json.dumps({**r,"recorded_utc":now()},ensure_ascii=False)+"\n")
    inputs={trial:{r["frame_id"]:r for r in rows(TRACK/f"datasets/derived/tracker_approved_index/{trial}.jsonl")}
            for trial in cfg["trials"]}
    with (root/"data_lineage.csv").open("x",newline="",encoding="utf-8") as out:
        w=csv.writer(out)
        w.writerow(["trial","source_group","method","frame_id","record","file","sha256","source_dependencies"])
        for row in rows(root/"results/quality_decisions.jsonl"):
            ctx=row["trial"],row["source_group"],row["method"],row["frame_id"]
            sensor=inputs[row["trial"]][row["frame_id"]]
            keys=("rgb","depth","support_mask")
            for key in keys:
                asset=sensor[key]
                w.writerow([*ctx,key,str(TRACK/asset),pre["track_verified_sha256"][asset],"audit/online_preselection.json"])
            mask=row["prediction_mask"]
            if mask:
                w.writerow([*ctx,"frozen_tracker_mask",str(TRACK/mask),pre["track_verified_sha256"][mask],
                            str(TRACK/"audit/prediction_seal.json")])
            candidate=row["outside_support_mask"]
            if candidate:
                w.writerow([*ctx,"online_outside_support",candidate,gate["files_sha256"][candidate],
                            f"trial/{row['trial']}::frame/{row['frame_id']} | configs/quality_protocol.json | scripts/quality_gate.py"])
        for f in fig["figures"]:
            for kind,meta in f["artifacts"].items():
                w.writerow([f["figure"],"","","",kind,meta["path"],meta["sha256"],"figures/figure_manifest.json"])
    files={}
    for p in sorted(root.rglob("*")):
        need(not p.is_symlink(),"Release contains a symlink")
        if p.is_file():
            files[p.relative_to(root).as_posix()]=sha(p)
    dump(root/"experiment_manifest.json",{
        "task":"SIM-VT-QUALITY-02","sealed_utc":now(),"status":"seen-source developmental validation",
        "independent_source_groups":3,"untouched_test_groups":0,"independent_contact_groups":1,
        "n_regular_exposures":308,"new_physical_trials":0,"new_mj_steps":0,"new_renders":0,
        "new_yolo_calls":0,"hardware_connected":False,"training":False,"model_adjusted":False,
        "original_gate1":"BLOCKED_AT_GATE_1","carton_dynamic_admission":"NOT_ENTERED","formal_m0_m6":"HOLD",
        "actual_online_handoff_verified":False,"outputs_sha256":files})
    files["experiment_manifest.json"]=sha(root/"experiment_manifest.json")
    with (root/"SHA256SUMS").open("x",encoding="utf-8") as f:
        for k,d in sorted(files.items()):
            f.write(d+"  "+k+"\n")
    print("Sealed",len(files),"files.")


if __name__=="__main__":
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("--root",type=Path,required=True)
    seal(p.parse_args().root)
