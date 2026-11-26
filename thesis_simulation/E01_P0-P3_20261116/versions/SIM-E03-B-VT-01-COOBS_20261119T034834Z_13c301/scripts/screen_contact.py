"""Frozen archive control/target inference. No MuJoCo import or stepping."""
import argparse
from datetime import datetime, timezone
import csv
import hashlib
import importlib.util
import json
import os
from pathlib import Path
import shutil
import subprocess
import sys

VERSIONS = Path("/home/zhuyupei/ssd_data/大论文/E01_P0-P3_20261116/versions")
BASELINE = VERSIONS / "SIM-E03-B-VT-01_20261119T024013Z_06829a"
E02 = VERSIONS / "SIM-E02-B_20261118T082354Z_1ba6ab"
E01 = VERSIONS / "SIM-E01-01_20261118T043732Z_87707d"
E02_DATA = E02 / "datasets/SIM_E02_B"
TRIAL = "view_contact_01"
RECEIPT = "configs/screen_contact_frozen.json"
PICKS = {
    95: "precontact_positive_control",
    156: "right_onset_previous",
    157: "right_onset",
    158: "right_onset_next",
    159: "right_contact_archived_miss_control",
    160: "right_contact_neighbor",
    167: "bilateral_onset_previous_unscheduled",
    168: "pre_bilateral_right_contact_archived_miss_control",
    169: "bilateral_onset",
    170: "bilateral_onset_next",
    171: "bilateral_onset_next_regular",
}
FOCUS = {157, 158, 160, 167, 169, 170, 171}
ASSETS = ("rgb_path", "depth_path", "depth_support_mask")


def stamp():
    return datetime.now(timezone.utc).isoformat()


def sha(path):
    digest = hashlib.sha256()
    with open(path,"rb") as f:
        for block in iter(lambda:f.read(1024*1024),b""):
            digest.update(block)
    return digest.hexdigest()


def load(path):
    return json.loads(path.read_text(encoding="utf-8"))


def rows(path):
    with path.open(encoding="utf-8") as f:
        return [json.loads(l) for l in f if l.strip()]


def dump(path, values):
    with path.open("x", encoding="utf-8") as f:
        json.dump(values,f,indent=2,ensure_ascii=False,allow_nan=False)
        f.write("\n")


def check(test, reason):
    if not test:
        raise RuntimeError(reason)


def sums(folder):
    return dict(line.split("  ",1)[::-1] for line in (folder/"SHA256SUMS").read_text().splitlines())


def verified(folder, path, inventory):
    path = path.resolve(strict=True)
    rel = path.relative_to(folder).as_posix()
    digest = sha(path)
    check(inventory[rel] == digest, "Changed source: "+str(path))
    return {"path":str(path),"sha256":digest}


def mount(root):
    check(root.parent == VERSIONS and root.name.startswith("SIM-E03-B-VT-01-COOBS_"), "Invalid release scope")
    r = json.loads(subprocess.check_output(["findmnt","-J","-T",str(VERSIONS),"-o","TARGET,SOURCE,FSTYPE,UUID,OPTIONS"]))
    dev, = r["filesystems"]
    check(dev["target"] == "/home/zhuyupei/ssd_data" and dev["fstype"] == "ext4" and
          dev["uuid"] == "32eb02e3-31f1-42c4-9b1a-6af81f5751e3" and
          "rw" in dev["options"].split(","),"Expected writable SSD mount")
    return dev


def plan(root):
    dev = mount(root)
    root.mkdir(exist_ok=False)
    for name in ("configs","logs","audit","results","datasets","datasets/supervision","reports","scripts"):
        (root/name).mkdir()
    dump(root/"audit/storage.json",dev)
    p_start = sorted(((root.parent/"SIM-E03-B-VT-01_20261119T024013Z_06829a").glob("*manifest.json")))
    dump(root/"audit/baseline_manifest_snapshot.json",
         {p.name:sha(p) for p in [*p_start,BASELINE/"SHA256SUMS",BASELINE/"data_lineage.csv"]})
    inv, baseline_inv=sums(E02), sums(BASELINE)
    inp = E02_DATA/"annotations"/TRIAL/"frames.jsonl"
    pred_path = E02_DATA/"yolo_predictions"/TRIAL/"predictions.jsonl"
    geom_path = E02/"results/SIM_E02_B/vision"/(TRIAL+"_frames.jsonl")
    protocol = BASELINE/"configs/diagnostic_protocol.json"
    perception = verified(E01,E01/"scripts/run_perception.py",sums(E01))
    inputs = {p.name:verified(E02,p,inv) for p in (inp,pred_path,geom_path)}
    old=sum(load(BASELINE/"results/aggregate_coverage.json")["nominal_native_exposure_and_tactile_by_source_contact_label"][k]["scheduled_frames"]
            for k in ("left_only_contact","right_only_contact","bilateral_contact"))
    img_rows = rows(inp)
    pred_rows = rows(pred_path)
    cases=[]
    for fid,role in PICKS.items():
        row, original = img_rows[fid], pred_rows[fid]
        check(row["frame_id"] == original["frame_id"] == fid, "Source identity mismatch")
        expected="detected" if fid == 95 else "no_detection" if "miss_control" in role else "not_scheduled"
        check(original["detection_status"] == expected, "Selected case archive status mismatch")
        cases.append({"frame_id":fid,"role":role,"source_step":row["physics_step"],"source_time_s":row["timestamp_sim"],
                      "regular_sample":row["regular_sample"],"camera_intrinsics":row["camera_intrinsics"],
                      "archive_detection_status":expected, "allow_as_contact_candidate":fid in FOCUS,
                      "inputs":{k:verified(E02,E02/row[k],inv) for k in ASSETS},
                      "original_prediction_mask":verified(E02,E02/original["predicted_mask"],inv) if expected=="detected" else None})
    check(old==82, "Unexpected archived contact call count")
    dump(root/RECEIPT, {"frozen_before_inference_at_utc":stamp(),"new_mj_steps_allowed":0,
                       "preselection_basis":"right + bilateral contact event times and their original near neighbors; no new inference was read",
                       "adjacency_rule":"consecutive archived frame IDs, both contact-labeled and diagnostic-valid, no intervening physical no-contact span",
                       "min_consecutive_contact_predictions":2, "frozen_offline_target_iou":.5,
                       "diagnostic":verified(BASELINE,protocol,baseline_inv),"perception":perception,"trial":TRIAL,
                       "reference_inputs":inputs,"archived_contact_misses_preserved":old,"cases":cases})
    (root/"audit/frozen_selection.sha256").write_text(sha(root/RECEIPT)+"  "+RECEIPT+"\n")
    print("Frozen selection",root)


def run(root):
    import numpy as np
    mount(root)
    receipt=root/RECEIPT
    check(sha(receipt)==(root/"audit/frozen_selection.sha256").read_text().split()[0], "Preselection altered")
    spec=load(receipt)
    verified_inputs=list(spec["reference_inputs"].values())+[spec["diagnostic"],spec["perception"]]
    for f in verified_inputs:
        check(sha(f["path"])==f["sha256"], "Input changed: "+f["path"])
    runtime=root/"logs/frozen_runtime"
    runtime.mkdir()
    os.chdir(runtime)
    for k,sub in (("YOLO_CONFIG_DIR","yolo"),("XDG_CACHE_HOME","cache"),("MPLCONFIGDIR","mpl"),("TORCH_HOME","torch")):
        path=runtime/sub
        path.mkdir()
        os.environ[k]=str(path)
    os.environ["YOLO_OFFLINE"]="true"
    path=spec["perception"]["path"]
    loader=importlib.util.spec_from_file_location("vt_frozen_run_perception",path)
    p=importlib.util.module_from_spec(loader)
    sys.modules[loader.name]=p
    loader.loader.exec_module(p)
    detector=p.FrozenDetector(root)
    result_root=root/"datasets"/"archived_screen"
    (result_root/"masks").mkdir(parents=True)
    (result_root/"input").mkdir()
    dump(root/"audit/frozen_detector_runtime.json",detector.provenance)
    pred_rows = []
    with (result_root/"predictions.jsonl").open("x",encoding="utf-8") as handle:
        for case in spec["cases"]:
            fid=case["frame_id"]
            raw={}
            for k,f in case["inputs"].items():
                src=Path(f["path"])
                ext=src.suffix
                dst=result_root/"input"/f"{fid:06d}_{k}{ext}"
                shutil.copyfile(src,dst)
                check(sha(dst)==f["sha256"],"Local sensor payload differs: "+str(src))
                raw[k]=dst.relative_to(root).as_posix()
            data={**raw,"frame_id":fid,"timestamp_sim":case["source_time_s"],"regular_sample":case["regular_sample"],
                  "camera_intrinsics":case["camera_intrinsics"]}
            prediction,_=p.prediction_record(root,result_root,detector,p.ObservationFrame.from_row(data),True)
            p.write_jsonl(handle,prediction)
            pred_rows.append(prediction)
    dump(root/"audit/predictions_before_offline_supervision.json",
         {"new_inference_calls":len(pred_rows),"predictions_sha256":sha(result_root/"predictions.jsonl"),
          "utc":stamp(),"online_inference_delivery_measured":False,"mj_step_calls":0,"detector_input":"original full-size RGB only"})
    geometry = {r["frame_id"]:r for r in rows(Path(spec["reference_inputs"][TRIAL+"_frames.jsonl"]["path"]))}
    archive_preds = {r["frame_id"]:r for r in rows(Path(spec["reference_inputs"]["predictions.jsonl"]["path"]))}
    cfg=load(Path(spec["diagnostic"]["path"]))
    eval_records=[]
    controls_ok=True
    old_inv=sums(E02)
    accepted=[]
    for case,pred in zip(spec["cases"],pred_rows):
        fid=case["frame_id"]
        g=geometry[fid]
        ratio=(pred["depth_quality"] or {}).get("valid_depth_ratio")
        mask=None if pred["predicted_mask"] is None else np.load(root/pred["predicted_mask"],allow_pickle=False).astype(bool)
        iou=None
        g_mask=verified(E02,Path(g["visible_mask_path"]),old_inv)
        if mask is not None:
            visible=np.load(g_mask["path"],allow_pickle=False).astype(bool)
            check(visible.shape==mask.shape,"Offline evaluation raster mismatch")
            iou=int((visible & mask).sum()) / max(1,int((visible | mask).sum()))
        ok_target=(iou is not None and iou >= spec["frozen_offline_target_iou"])
        ok_depth=(ratio is not None and ratio >= cfg["positive_visual_depth_score_candidate"])
        historical = case["archive_detection_status"]
        control_match = None
        if historical=="detected":
            old=case["original_prediction_mask"]
            check(sha(old["path"])==old["sha256"], "Changed positive control mask")
            control_match=bool( mask is not None and np.array_equal(np.load(old["path"],allow_pickle=False)>0,mask)
                          and abs(pred["confidence"]-archive_preds[fid]["confidence"])<1e-6 and ok_target and ok_depth)
        elif historical=="no_detection":
            control_match=pred["detection_status"]=="no_detection"
        controls_ok=controls_ok and (control_match is not False)
        contact=g["contact_state_gt_offline_only"]
        if case["allow_as_contact_candidate"] and contact!="none" and ok_target and ok_depth:
            accepted.append(fid)
        eval_records.append({"trial":TRIAL,"frame_id":fid,"simulation_step":case["source_step"],
          "simulation_time_s":case["source_time_s"],"role":case["role"],"offline_physical_contact":contact,
          "offline_fov_truncated":g["fov_truncated"],"offline_geometry_status":g["target_geometry_state"],
          "offline_visible_px":g["visible_px"],"offline_projected_px":g["projected_px"],
          "offline_out_of_frame":g["target_geometry_state"]=="out_of_fov" or
                 bool(g["visible_px"]==0 and g["projected_px"]==0),
          "offline_occluder_px":sum(g["occluder_pixels"].values()),
          "offline_ground_truth_mask_sha256":g_mask["sha256"],"archived_original_status":historical,
          "screen_status":pred["detection_status"],"frozen_confidence":pred["confidence"],
          "prediction_mask_area_px":pred["mask_area"],"predicted_support_depth_ratio":ratio,
          "prediction_depth_diagnostic_pass":ok_depth,"offline_target_match_iou":iou,"offline_target_match":ok_target,
          "mask_asset":pred["predicted_mask"],"archive_control_match":control_match,
          "offline_inference_elapsed_s":pred["prediction_time_wall_s"],"screening_only":True})
    with (root/"datasets/supervision/archived_screen_evaluation.csv").open("x",newline="",encoding="utf-8") as f:
        writer=csv.DictWriter(f,fieldnames=eval_records[0].keys()); writer.writeheader(); writer.writerows(eval_records)
    pair_candidates=[]
    if any(b == a+1 for a,b in zip(accepted,accepted[1:])):
        physical_path=E02_DATA/"physics_truth"/TRIAL/"steps.jsonl"
        verified(E02,physical_path,old_inv)
        physical=rows(physical_path)
        by_frame={r["frame_id"]:r for r in eval_records}
        for a,b in zip(accepted,accepted[1:]):
            if b!=a+1:
                continue
            low,high=[by_frame[i]["simulation_step"] for i in (a,b)]
            if all(row["contact_state_gt"]!="none" for row in physical[low:high+1]):
                pair_candidates.append([a,b])
    result={"controls_pass":controls_ok,"new_inference_total":len(pred_rows),"supplemented_unscheduled":sum(c["archive_detection_status"]=="not_scheduled" for c in spec["cases"]),
            "contact_candidate_frames":sorted(FOCUS),"usable_contact_frame_ids":accepted,"consecutive_usable_contact_pairs":pair_candidates,
            "inference_errors":sum(pred["detection_status"]=="inference_error" for pred in pred_rows),"new_dynamic_trials":0,
            "new_mj_steps":0,"gate1_archive_pass":bool(controls_ok and pair_candidates)}
    dump(root/"results/archived_screen_summary.json",result)
    print(json.dumps(result,ensure_ascii=False))


if __name__=="__main__":
    cli=argparse.ArgumentParser(description=__doc__)
    cli.add_argument("operation",choices=["plan","infer"])
    cli.add_argument("--root",type=Path,required=True)
    args=cli.parse_args()
    (plan if args.operation=="plan" else run)(args.root)
