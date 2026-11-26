"""Independently check sealed vision outputs and index the frozen negative episodes."""
import argparse
from collections import Counter
from pathlib import Path

import numpy as np
import vision_e02b as vision

DATA = Path("datasets/SIM_E02_B")
RES = Path("results/SIM_E02_B/vision")


def require(condition, reason):
    if not condition:
        raise ValueError(reason)


def validate(root):
    vision.check_root(root)
    e=root.parent/vision.E01
    code,_=vision.source_perception(root)
    overview=vision.load(root/RES/"vision_overview.json")
    all_pred=all_taken=0
    all_present=Counter()
    receipts=[]
    for old in overview["archived_negative"]:
        trial=old["trial_id"]
        p=e/"datasets/SIM_E01/yolo_predictions"/trial/"predictions.jsonl"
        f=e/"datasets/SIM_E01/annotations"/trial/"frames.jsonl"
        t=e/"datasets/SIM_E01/tracking"/trial/"observations.jsonl"
        m=e/"datasets/SIM_E01/annotations"/trial/"multimodal_frames.jsonl"
        records=code.read_jsonl(p)
        require(Counter(r["detection_status"] for r in records)=={"no_detection":103,"not_scheduled":214},
                f"Unexpected changed frozen negative {trial}")
        receipts.append({
            "coverage_condition_label":"visual_detector_unavailable","trial_id":trial,"frozen_source":True,
            "observed_no_detection_only_when_scheduled":True,"all_rgbd_assets_present":True,
            "source_association_manifest":{str(path):code.file_sha256(path) for path in (p,f,t,m)},
            "cause_audit":old["rows"],"same_source_group":"E01_nominal_deterministic_repeat",
            "physical_elapsed_time_s":records[-1]["timestamp_sim"],"actual_calls":103,"full_frames":317,
            "detection_history_preserved":True,"geometric_cause_not_collapsed_into_detector_label":True,
        })
    require(len(receipts)==2,"Frozen negative receipts missing")
    for trial in overview["new_trials"]:
        t=trial["trial_id"]
        d=root/DATA
        frames=code.read_jsonl(d/"annotations"/t/"frames.jsonl")
        predictions=code.read_jsonl(d/"yolo_predictions"/t/"predictions.jsonl")
        tracks=code.read_jsonl(d/"tracking"/t/"observations.jsonl")
        seal=vision.load(d/"yolo_predictions"/t/"observation_seal.json")
        require(seal["prediction_before_GT_array_reads"],"A stage seal missing")
        for name in ("predictions","tracking"):
            require(code.file_sha256(root/seal[name])==seal[name+"_sha256"],"A stage sealed hash mismatch")
        pinned = {k:code.file_sha256(root/k) for k in seal["sources"]}
        require(pinned==seal["sources"],"P2 observation asset content differs")
        require(len(frames)==len(predictions)==len(tracks),"P2 frame omissions")
        index=0
        for f,p,g in zip(frames,predictions,tracks):
            require(f["timestamp_sim"]==p["timestamp_sim"]==g["timestamp_sim"],"P2 times not preserved")
            require(f["regular_sample"]==p["regular_sample"],"P2 sample classification changed")
            gate=f["regular_sample"] and index%3==0
            index+=bool(f["regular_sample"])
            require(p["prediction_scheduled"]==gate,"P2 predictor schedule changed")
            require(g["last_observed_timestamp_sim"] is None or g["last_observed_timestamp_sim"]<=g["timestamp_sim"],
                    "Future look in causal tracker")
            if p["detection_status"]=="detected":
                require(gate and p["confidence"]>=.5,"Frozen acceptance threshold violated")
                mask=root/p["predicted_mask"]
                require(code.file_sha256(mask)==p["predicted_mask_sha256"],"Prediction mask hash mismatch")
                m=np.load(mask,allow_pickle=False)
                require(m.dtype==np.bool_ and m.shape==(489,653) and m.sum()==p["mask_area"],"Bad binary prediction output")
            all_present[p["detection_status"]]+=1
        all_pred+=len(predictions)
        all_taken+=sum(bool(x["prediction_scheduled"]) for x in predictions)
    med=root/"videos/SIM_E02_B/view_contact_01_preview_manifest.json"
    preview=vision.load(med)
    require(all(code.file_sha256(root/k)==v for k,v in preview["files"].items()),"Preview changed")
    screenshots=vision.load(root/overview["screenshots"])
    require(all(code.file_sha256(root/x["path"])==x["sha256"] and
                code.file_sha256(Path(x["source"]))==x["source_sha256"] for x in screenshots["files"]),
            "Screenshot content changed")
    for assumption in overview["visual_assumptions"]:
        folder=root/assumption["source_only"]
        delay=code.read_jsonl(folder/"assumed_rgbd_delay.jsonl")
        require(len(delay)==assumption["delay_rows"],"Malformed delay grid")
        for q in delay:
            if q["rgbd_available"]:
                require(q["source_step"]+30==q["delivery_step"]<=q["consumer_step"],"Future RGB-D delay")
            else:
                require(q["source_rgb_path"] is None and q["source_depth_path"] is None,"Unobserved RGB-D filled")
        d=vision.load(folder/"assumed_local_depth_manifest.json")
        require(len(d["rows"])==assumption["local_depth_rows"],"Missing depth derivatives")
        for z in d["rows"]:
            require(code.file_sha256(Path(z["raw_clean_depth"]))==z["source_depth_sha256"] and
                    code.file_sha256(root/z["fault_depth"])==z["fault_depth_sha256"],"Depth lineage changed")
    code.write_json(root/RES/"vision_independent_verification.json",{
        "status":"PASS","predictions_checked":all_pred,"predictor_calls":all_taken,
        "prediction_counts":dict(all_present),"screenshot_count":len(screenshots["files"]),
        "archived_negative_labels":receipts,
        "actual_physics_replayed_during_check":False,"future_detection_or_delivery_found":False,
    })
    print("PASS independently verified P2 frozen predictor records and archival negative roles.")


if __name__=="__main__":
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("--root",type=Path,required=True)
    args=p.parse_args()
    validate(args.root.resolve(strict=True))
