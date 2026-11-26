"""Write the ROI evidence/decision ledger and seal the new release only."""
import argparse
import csv
import json
from pathlib import Path

from plan_roi import mount, mutable_source_snapshot, need, now, read, sha, write
from run_roi import verify_seal


def close(root):
    need(mount(root)==read(root/"audit/storage.json"),"SSD mount changed")
    initial=read(root/"audit/protected_archive_manifests.json")
    need(mutable_source_snapshot()==initial,"An archive manifest changed")
    branch_seals={branch:verify_seal(root,branch) for branch in "AB"}
    cfg=read(root/"configs/frozen_frame_and_roi_plan.json")
    summary=read(root/"results/roi_summary.json")
    qa=read(root/"audit/independent_output_qa.json")
    need(qa["status"]=="PASS" and qa["source_results_sha256"]==sha(root/"results/roi_summary.json")
         and qa["raw_copy_and_crop_exact"] and qa["trace_box_remap_exact"],"Independent output check failed")
    need(summary["paired_frames"]==len(cfg["frames"])==10 and summary["contact_frames"]==9 and
         summary["independent_physical_groups"]==2,"Unverified frame or group count")
    need(summary["new_detector_calls"]==sum(s["actual_instrumented_calls"] for s in branch_seals.values())+3 and
         summary["new_physical_trials"]==summary["new_mj_steps"]==0,"Execution scope changed")
    allowed=set()
    for r in cfg["frames"]:
        for a in r["images"].values():
            need(sha(root/a["released"])==sha(a["path"])==a["sha256"],"Immutable raw source mismatch")
            allowed.add(a["released"])
    need(len(allowed)==30,"RGB-D or support assets missing")
    transitions=[
        ("archived_baseline","VERIFIED_READ_ONLY","audit/roi_baseline_audit.json"),
        ("frame_and_roi_preselection","FROZEN_BEFORE_INFERENCE","configs/frozen_frame_and_roi_plan.json"),
        ("full_image_control_integrity","PASS","audit/nonintrusive_controls.json"),
        ("A_candidate_stage_seal","SEALED_BEFORE_EVALUATION","audit/A_prediction_before_supervision.json"),
        ("A_contact_miss_location","9_BEFORE_NMS_AT_CONFIDENCE","datasets/supervision/A_candidate_stages.csv"),
        ("B_candidate_stage_seal","SEALED_BEFORE_EVALUATION","audit/B_prediction_before_supervision.json"),
        ("fixed_ROI_comparison","0_GAIN_1_LOSS","results/paired_A_B_by_frame.csv"),
        ("cross_source_and_episode_adjacency","0_REPEAT","results/roi_summary.json"),
        ("physical_trials_and_steps","0_TRIALS_0_STEPS","results/roi_summary.json"),
        ("carton_dynamic_admission","NOT_ENTERED","results/roi_summary.json"),
        ("formal_M0_M6","HOLD","results/roi_summary.json"),
    ]
    evidence=transitions+[
        ("independent_recheck","VERIFIED","audit/independent_output_qa.json"),
        ("mapped_visual_examples","PRESERVED","results/paired_visual_evidence_source.json"),
        ("paired_prediction_mask","A_FRAME_95","datasets/prediction/A/view_contact_01__000095/predicted_mask_original.npy"),
    ]
    with (root/"evidence_ledger.csv").open("x",newline="",encoding="utf-8") as f:
        w=csv.writer(f)
        w.writerow(["record","conclusion","artifact","sha256"])
        for name,status,key in evidence:
            w.writerow([name,status,key,sha(root/key)])
    with (root/"audit/decision_log.jsonl").open("x",encoding="utf-8") as out:
        for name,status,path in transitions:
            out.write(json.dumps({"decision":name,"status":status,"evidence":path,
                                  "evidence_sha256":sha(root/path),"recorded_utc":now()},ensure_ascii=False)+"\n")
    with (root/"data_lineage.csv").open("x",newline="",encoding="utf-8") as f:
        w=csv.writer(f)
        w.writerow(["source_group","trial","frame_id","step","asset_role","artifact","sha256","source_or_dependencies"])
        for r in cfg["frames"]:
            prefix=[r["source_group"],r["trial"],r["frame_id"],r["source_step"]]
            for role,rec in r["images"].items():
                w.writerow(prefix+[role,rec["released"],rec["sha256"],rec["path"]])
            roi_path="datasets/crop/"+r["key"]+".png"
            w.writerow(prefix+["B_lossless_crop",roi_path,sha(root/roi_path),r["images"]["rgb_path"]["released"]])
            for branch in ("A","B"):
                stem=f'datasets/prediction/{branch}/{r["key"]}/'
                trace=read(root/(stem+"trace.json"))
                for asset in (stem+"trace.json",stem+"candidate_trace.npz",trace["mask_original"]):
                    if asset:
                        w.writerow(prefix+[branch+"_frozen_inference",asset,sha(root/asset),
                                           trace["rgb_actually_used"]+" | configs/frozen_frame_and_roi_plan.json | scripts/vt_roi_trace.py"])
    reports=list((root/"reports").glob("SIM-E03-B-VT-01_*.md"))
    need(len(reports)==1,"Required evaluation report missing")
    files={}
    for path in sorted(root.rglob("*")):
        need(not path.is_symlink(),"Unexpected output symlink")
        if path.is_file():
            files[path.relative_to(root).as_posix()]=sha(path)
    write(root/"experiment_manifest.json",{
        "task":"SIM-E03-B-VT-01 frozen YOLO and fixed ROI diagnostic","sealed_utc":now(),
        "base_COOBS_status_retained":"BLOCKED_AT_GATE_1","coobservation_status_not_reopened":True,
        "carton_dynamic_admission":"NOT_ENTERED","formal_M0_M6":"HOLD","new_MuJoCo_steps":0,
        "new_dynamic_trials":0,"new_detector_image_calls":summary["new_detector_calls"],
        "new_training":False,"hardware_connected":False,"independent_qa_record_sha256":files["audit/independent_output_qa.json"],
        "baseline_archives_rechecked":initial,"assets":files})
    files["experiment_manifest.json"]=sha(root/"experiment_manifest.json")
    with (root/"SHA256SUMS").open("x",encoding="utf-8") as f:
        for key in sorted(files):
            f.write(files[key]+"  "+key+"\n")
    print(f"Sealed {len(files)} file hashes.")


if __name__=="__main__":
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("--root",type=Path,required=True)
    close(p.parse_args().root)
