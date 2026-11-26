"""Freeze the source frames and a single camera-ray-defined comparison rectangle."""
import argparse
import hashlib
import json
import math
from pathlib import Path
import shutil
import subprocess
from datetime import datetime, timezone

VERSIONS = Path("/home/zhuyupei/ssd_data/大论文/E01_P0-P3_20261116/versions")
COOBS = VERSIONS/"SIM-E03-B-VT-01-COOBS_20261119T034834Z_13c301"
E02 = VERSIONS/"SIM-E02-B_20261118T082354Z_1ba6ab"
E01 = VERSIONS/"SIM-E01-01_20261118T043732Z_87707d"
B = E02/"datasets/SIM_E02_B"
PICKS = {
    "view_contact_01": {
        95:"historical_positive_integrity_control",
        157:"first_right_contact",
        158:"right_contact_next_exposure",
        159:"historical_scheduled_miss_integrity_control",
        168:"historical_scheduled_miss_integrity_control",
        169:"first_bilateral_contact",
        170:"bilateral_contact_next_exposure",
    },
    "right_02": {
        73:"cross_source_first_right_contact",
        74:"cross_source_historical_scheduled_miss",
        75:"cross_source_right_contact_next_exposure",
    },
}


def now():
    return datetime.now(timezone.utc).isoformat()


def sha(path):
    digest = hashlib.sha256()
    with Path(path).open("rb") as f:
        for block in iter(lambda:f.read(1<<20),b""):
            digest.update(block)
    return digest.hexdigest()


def read(path):
    return json.loads(Path(path).read_text(encoding="utf-8"))


def rows(path):
    with Path(path).open(encoding="utf-8") as f:
        return [json.loads(l) for l in f if l.strip()]


def write(path, data):
    with Path(path).open("x",encoding="utf-8") as f:
        json.dump(data,f,ensure_ascii=False,allow_nan=False,indent=2)
        f.write("\n")


def need(condition, reason):
    if not condition:
        raise RuntimeError(reason)


def inventory(root):
    return dict(l.split("  ",1)[::-1] for l in (root/"SHA256SUMS").read_text().splitlines())


def verify(path, root, inv):
    path=Path(path).resolve(strict=True)
    digest=sha(path)
    need(inv[path.relative_to(root).as_posix()]==digest,"Archive SHA-256 mismatch: "+str(path))
    return {"path":str(path),"sha256":digest}


def mount(root, write_required=True):
    need(root.parent==VERSIONS and root.name.startswith("SIM-E03-B-VT-01-ROI_"),"Expected new SSD ROI version")
    raw = subprocess.check_output(["findmnt","-J","-T",str(VERSIONS),"-o","TARGET,SOURCE,FSTYPE,UUID,OPTIONS"])
    r,=json.loads(raw)["filesystems"]
    need(r["target"]=="/home/zhuyupei/ssd_data" and r["fstype"]=="ext4" and
         r["uuid"]=="32eb02e3-31f1-42c4-9b1a-6af81f5751e3" and
         (not write_required or "rw" in r["options"].split(",")),"Wrong SSD identity or read-only")
    return r


def mutable_source_snapshot():
    roots=[COOBS,E02,E01]
    items={}
    for root in roots:
        for leaf in [root/"SHA256SUMS",*root.glob("*manifest.json")]:
            items[str(leaf)]=sha(leaf)
    return items


def plan(root):
    dev=mount(root)
    root.mkdir(exist_ok=False)
    for d in ("audit","configs","datasets","logs","reports","results","scripts","datasets/original",
              "datasets/crop","datasets/prediction","datasets/supervision"):
        (root/d).mkdir()
    write(root/"audit/storage.json",dev)
    write(root/"audit/protected_archive_manifests.json",mutable_source_snapshot())
    ci,ei=inventory(COOBS),inventory(E02)
    coobs_files=[
        "results/coobservation_status.json","audit/frozen_detector_runtime.json","audit/archived_contact_misses_82.csv",
        "configs/screen_contact_frozen.json","evidence_ledger.csv","audit/decision_log.jsonl",
        "datasets/static_screen/static_render_receipt.json","reports/SIM-E03-B-VT-01_接触期当前视触觉补证报告.md"
    ]
    source={name:verify(COOBS/name,COOBS,ci) for name in coobs_files}
    original_status=read(COOBS/coobs_files[0])
    need(original_status["status"]=="BLOCKED_AT_GATE_1" and original_status["archived_scheduled_contact_misses_preserved"]==82,
         "Expected sealed Gate 1 evidence")
    detector=read(COOBS/coobs_files[1])
    need(detector["parameters"]=={"conf":.50,"iou":.45,"imgsz":640,"device":"cpu","target_class":"carton",
        "expected_task":"segment","require_instance_mask":True},"Unexpected detector contract")
    for k in ["weight","wrapper"]:
        need(sha(detector[k+"_path"])==detector[k+"_sha256"],"Frozen detector artifact changed")
    p1=verify(E01/"scripts/run_perception.py",E01,inventory(E01))
    model=verify(E02/"models/SIM_E02_B/carton_proxy/model.xml",E02,ei)
    split=E02/"results/SIM_E02_B/split_and_shortcut_audit.json"
    group_source=verify(split,E02,ei)
    group_for_trial={t:g for g,v in read(split)["groups"].items() for t in v["trial_ids"]}
    k=None
    frames=[]
    for trial,selection in PICKS.items():
        annotation=B/"annotations"/trial/"frames.jsonl"
        pred=B/"yolo_predictions"/trial/"predictions.jsonl"
        index=verify(annotation,E02,ei)
        pred_index=verify(pred,E02,ei)
        ar=rows(annotation)
        historical=rows(pred)
        for fid, role in selection.items():
            item, historic=ar[fid],historical[fid]
            need(item["frame_id"]==historic["frame_id"]==fid,"Wrong immutable frame row")
            if k is None:
                k=item["camera_intrinsics"]
            need(k==item["camera_intrinsics"] and (k["width"],k["height"])==(653,489),"Camera changed")
            files={}
            key=f"{trial}__{fid:06d}"
            for field, dest in (("rgb_path","rgb.png"),("depth_path","depth.npy"),("depth_support_mask","support.npy")):
                src=E02/item[field]
                rec=verify(src,E02,ei)
                local=f"datasets/original/{key}/{dest}"
                (root/local).parent.mkdir(exist_ok=True)
                shutil.copyfile(src,root/local)
                need(sha(root/local)==rec["sha256"],"SSD copy differs")
                files[field]={**rec,"released":local}
            frames.append({"trial":trial,"source_group":group_for_trial[trial],"frame_id":fid,
                "key":key,"source_time_s":item["timestamp_sim"],"source_step":item["physics_step"],"role":role,
                "annotation_index":index,"original_prediction_index":pred_index,"original_detect_status":historic["detection_status"],
                "images":files,"camera_intrinsics":k})
    x0=math.floor(k["cx"]-.5*k["fx"])
    x1=math.ceil(k["cx"]+.5*k["fx"])
    y0=math.floor(k["cy"]-.25*k["fy"])
    rectangle=[x0,y0,x1,k["height"]]
    need(rectangle==[127,151,523,489],"Geometry-only preselected ROI no longer matches calibrated input")
    write(root/"configs/frozen_frame_and_roi_plan.json",{
        "freeze_time_utc":now(),"frame_count":len(frames),"frames":frames,
        "roi":{"xyxy_half_open_full_raster":rectangle,"resolution_wh":[653,489],
               "optical_selection":{"x_over_z":[-.5,.5],"minimum_y_over_z":-.25,"bottom":"native image edge"},
               "cut_is_fixed_for_all_exposures":True,"no_development_physical_source_groups":True,
               "rule_basis":"rectangular forward work region on unchanged camera; central horizontal rays with lower workspace retained; unitless optical ray bounds, no observed-target fitting",
               "pre_selection_read_target_boxes_masks_images_or_inference":False,"trial_frame_data_used_only_for_reading_intrinsics_and_ids":True,
               "resize":"none for crop preparation; unchanged Ultralytics letterbox on each branch at parameter imgsz=640",
               "map_back":"native wrapper returns local bbox and original-input mask raster; offset bbox and paste binary mask on full image without resampling"},
        "frozen_detector":detector,"frozen_perception_code":p1,"frozen_carton_model":model,"frozen_group_registry":group_source,
        "parent_archive":source,
        "raw_candidate_target_iou":.50,"accepted_mask_target_iou":.50,"prediction_depth_diagnostic_fraction":.50,
        "candidate_association_scope":"offline geometry of visible target bounding box; compatible proposals are evidence of localization under IoU criterion, not semantic correctness",
        "mj_step_allowed":0,"dynamic_trials_allowed":0,"carton_dynamic_admission":"NOT_ENTERED","formal_m0_m6":"HOLD",
    })
    p=root/"configs/frozen_frame_and_roi_plan.json"
    (root/"audit/frozen_plan.sha256").write_text(sha(p)+"  "+p.relative_to(root).as_posix()+"\n")
    print("Predeclared", len(frames), "frames, ROI",rectangle,"SHA256",sha(p))


if __name__=="__main__":
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("--root",type=Path,required=True)
    plan(p.parse_args().root)
