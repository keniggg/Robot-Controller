"""Recount frozen historical controls using archived candidate arrays and original RGB-D, without model inference."""
import argparse
from collections import Counter
import csv
import hashlib
import json
import os
from pathlib import Path
import sys
from unittest.mock import patch

PARENT="SIM-VT-M3-REAPPEAR-01_20261122T055733Z_d27877"
DIAG="SIM-VT-DETECTOR-DIAG-01_20261122T073507Z_f57910"
IDS=[303,304,411,975,1391,*range(1411,1424)]

def digest(p):
    h=hashlib.sha256()
    with p.open("rb") as f:
        for block in iter(lambda:f.read(1048576),b""):
            h.update(block)
    return h.hexdigest()

def read(path):
    return json.loads(path.read_text())

def table(path):
    with path.open(encoding="utf-8-sig",newline="") as f:
        return {int(row["frame_id"]):row for row in csv.DictReader(f)}

def write_csv(path,items):
    with path.open("x",encoding="utf-8-sig",newline="") as f:
        w=csv.DictWriter(f,list(items[0]))
        w.writeheader()
        w.writerows(items)

def save(path,value):
    with path.open("x",encoding="utf-8") as f:
        json.dump(value,f,ensure_ascii=False,allow_nan=False,indent=2)
        f.write("\n")

def run(root):
    parent,diag=(root.parent/s for s in (PARENT,DIAG))
    refs={}
    manifests={}
    for base in [parent,diag]:
        manifests[base]={line.split("  ",1)[1]:line[:64] for line in (base/"SHA256SUMS").read_text().splitlines()}
        refs[str(base/"SHA256SUMS")]=digest(base/"SHA256SUMS")
    def checked(base,name):
        path=base/name
        value=digest(path)
        assert manifests[base][name]==value,path
        refs[str(path)]=value
        return path
    cfg=read(checked(parent,"configs/observation_vision.json"))
    env=read(checked(diag,"audit/detector_environment.json"))
    for key in ("weights","detector_code","detector_wrapper","numpy_init","torch_init","ultralytics_init","opencv_init","tracker_config"):
        ref=cfg["dependencies"][key]
        path=Path(ref["path"])
        assert digest(path)==ref["sha256"],path
        refs[str(path)]=ref["sha256"]
    for p,h in env["runtime_sources"].items():
        assert digest(Path(p))==h
        refs[p]=h
    sys.path[:0]=[str(parent/"source/worktree"),cfg["python_user_site"]]
    import mpl_toolkits
    mpl_toolkits.__path__=[str(Path(cfg["python_user_site"])/"mpl_toolkits")]+list(mpl_toolkits.__path__)
    os.environ.update(YOLO_OFFLINE="true",YOLO_AUTOINSTALL="false",YOLO_VERBOSE="false",PIP_NO_INDEX="1",WANDB_MODE="disabled",HF_HUB_OFFLINE="1")
    from simulation_validation import observation_pilot_vision as pilot
    checked(parent,"source/worktree/simulation_validation/observation_pilot_vision.py")
    local_cache=root/"audit/detector_runtime"
    local_cache.mkdir()
    pilot.use_local_caches(local_cache)
    import cv2,numpy as np,torch,ultralytics
    from ultralytics import YOLO
    from ultralytics.nn.tasks import BaseModel
    adapter=pilot.load_frozen("obspose_p0_frozen_detector",cfg["dependencies"]["detector_code"])
    with patch.object(YOLO,"predict",side_effect=RuntimeError("P0 prohibits inference")) as pred,patch.object(BaseModel,"forward",side_effect=RuntimeError("P0 prohibits forward")) as fw:
        model=adapter.FrozenDetector(parent)
        assert pred.call_count==fw.call_count==0
    prov=model.provenance.copy()
    assert prov["class_map"]=={0:"carton"} and prov["model_task"]=="segment"
    for k in ("weight_sha256","wrapper_sha256","parameters","torch_version","ultralytics_version","opencv_version"):
        assert prov[k]==env[k],k
    nms_path=Path(cfg["python_user_site"])/"ultralytics/utils/nms.py"
    refs[str(nms_path)]=digest(nms_path)
    nms_source=nms_path.read_text()
    assert "amax(1) > conf_thres" in nms_source and "conf.view(-1) > conf_thres" in nms_source
    tc=read(Path(cfg["dependencies"]["tracker_config"]["path"]))
    vis=parent/"raw/contact_attempt_001/vision"
    historic=table(checked(diag,"detection_score_vs_visibility.csv"))
    stages=table(checked(diag,"detector_stage_audit.csv"))
    visible_obs={r['frame_id']:r for r in map(json.loads,checked(parent,'raw/contact_attempt_001/vision/frames.jsonl').read_text().splitlines()) if r['frame_id'] in IDS}
    old_det={r['frame_id']:r for r in map(json.loads,checked(parent,'raw/contact_attempt_001/vision/detections.jsonl').read_text().splitlines()) if r['frame_id'] in IDS}
    rows=[];source_group_ids=set()
    for i in IDS:
        r=historic[i];s=stages[i];o=visible_obs[i];od=old_det[i]
        def asset(path,key):
            assert digest(path)==r[key]==manifests[parent][str(path.relative_to(parent))]
            refs[str(path)]=r[key]
            return path
        rgb_path=asset(Path(r["rgb_path"]),"rgb_sha256")
        depth_path=asset(Path(r["depth_path"]),"depth_sha256")
        assert r["frame_uid"]==o["frame_uid"]==od["frame_uid"] and o["rgb_sha256"]==r["rgb_sha256"] and o["depth_sha256"]==r["depth_sha256"]
        img=cv2.imread(str(rgb_path));z=np.load(depth_path,allow_pickle=False)
        support=np.load(checked(parent,str((vis/o["support_path"]).relative_to(parent))),allow_pickle=False)
        mask=np.load(asset(parent/r["visible_gt_path"],"visible_gt_sha256"),allow_pickle=False).astype(bool)
        projected=np.load(asset(parent/r["projected_gt_path"],"projected_gt_sha256"),allow_pickle=False).astype(bool)
        assert img.dtype==np.uint8 and mask.shape==projected.shape==z.shape==support.shape==img.shape[:2]==(489,653)
        valid=mask & support & np.isfinite(z) & (z>=.03) & (z<=2.0)
        assert int(mask.sum())==int(r["visible_pixels"]) and int(projected.sum())==int(r["unoccluded_in_frame_pixels"])
        assert int(valid.sum())==int(r["target_valid_depth_pixels"])
        yy,xx=np.nonzero(mask)
        target=np.array([xx.min(), yy.min(), xx.max()+1, yy.max()+1])
        ap=checked(diag,s["array_path"])
        with np.load(ap,allow_pickle=False) as ar:
            xy=ar["candidate_xyxy_local_clipped"].astype(np.float64)
            scores=ar["class_probabilities"][:,0].astype(np.float64)
            keep=np.asarray(ar["nms_kept_ids"])
            ann=np.maximum(0,np.minimum(xy[:,2:],target[2:])-np.maximum(xy[:,:2],target[:2])).prod(axis=1)
            union=np.maximum(0,xy[:,2:]-xy[:,:2]).prod(axis=1)+np.prod(target[2:]-target[:2])-ann
            overlap=np.divide(ann,union,out=np.zeros_like(ann),where=union>0)
            m=scores[overlap>=.5]
            n_conf=int((scores>.50).sum())
            assert len(scores)==int(s["decoded_candidates"]) and n_conf==int(s["after_conf"])
            assert len(keep)==int(s["after_nms"]) and scores.max()==float(r["max_carton_score"])
            assert len(m)==int(r["boxes_iou_ge_half"]) and m.max()==float(r["best_matching_score"])
        out_mask=s["accepted_mask_path"]
        cm={}
        if out_mask:
            pr=np.load(checked(diag,out_mask),allow_pickle=False).astype(bool)
            tp=int((pr&mask).sum());fp=int((pr&~mask).sum());fn=int((~pr&mask).sum())
            cm=dict(tp=tp,fp=fp,fn=fn,mask_iou=tp/(tp+fp+fn),mask_precision=tp/(tp+fp),mask_recall=tp/(tp+fn))
            assert abs(cm["mask_iou"]-float(r["accepted_instance_mask_iou"]))<1e-12
        extra=(i==1391)
        rows.append(dict(frame_id=i,frame_uid=r["frame_uid"],source_step=o["source_step"],simulation_time=o["source_time_s"],
            historical_group=r["group"],full_projection_fraction=float(r["in_frame_full_projection_fraction"]),
            projection_in_frame_px2=float(r["envelope_in_frame_px2"]),projection_full_px2=float(r["full_envelope_px2"]),
            clip_edges=r["crop_direction"],visible_pixels=int(mask.sum()),projected_inframe_pixels=int(projected.sum()),
            visible_bbox_w_px=int(target[2]-target[0]),visible_bbox_h_px=int(target[3]-target[1]),
            target_depth_valid_pixels=int(valid.sum()),target_depth_support_pixels=int((mask&support).sum()),
            target_depth_valid_over_visible=int(valid.sum())/int(mask.sum()),original_scheduled=od["scheduled"],
            original_status=od["status"],original_anchor=od["accepted_detector_anchor"],previous_cv_extra_call=extra,
            diag_terminal_stage=s["terminal_stage"],diag_status=s["status"],decoded=len(scores),finite_decoded=int(s["finite_decode"]),
            full_image_max_score=float(scores.max()),matched_candidates=len(m),matched_max_score=float(m.max()),
            max_candidate_bbox_iou=float(overlap.max()),global_top_bbox_iou=float(overlap[np.argmax(scores)]),
            after_conf=n_conf,after_nms=len(keep),instance_masks=int(s["nonempty_native_masks"]),
            legal_anchor=s["legal_anchor"],pred_domain_depth_ratio=s["prediction_depth_valid_ratio"],
            tp=cm.get("tp"),fp=cm.get("fp"),fn=cm.get("fn"),mask_iou=cm.get("mask_iou"),
            mask_precision=cm.get("mask_precision"),mask_recall=cm.get("mask_recall"),
            rgb_path=str(rgb_path),rgb_sha256=r["rgb_sha256"],depth_path=str(depth_path),depth_sha256=r["depth_sha256"],
            diagnostic_npz_path=str(ap),diagnostic_npz_sha256=refs[str(ap)]))
        source_group_ids.add(o["run_id"])
    assert len(source_group_ids)==1
    write_csv(root/"results/historical_controls.csv",rows)
    settings=dict(environment=prov,nms_source_file=str(nms_path),strict_conf='score > 0.50',task=prov['model_task'],
        mask_restore='YOLOv8ObjectDetector._instance_mask, _restore_mask, _mask_is_consistent',
        depth_range_m=[.03,2.0],depth_accept='valid_depth_ratio >= '+str(tc['depth_valid_ratio_min']),
        prediction_domain='eligible native depth support cells inside candidate mask',
        roi='full exposure',runtime='CPU',new_warmup=0,new_inference=0)
    save(root/"configs/detector_frozen.json",settings)
    receipt=dict(status="PASS",model_file_sha256=prov["weight_sha256"],decoded_rgbd_pairs=len(rows),
        checked_decoded_candidates=sum(x["decoded"] for x in rows),historical_groups=list(source_group_ids),
        legal_historical_diag=sum(r["legal_anchor"]=="True" for r in rows),formal_ab_calls=0,model_loading_forward_guard_count=0,
        formal_warmup_calls=0,inputs=refs,controls_sha256=digest(root/"results/historical_controls.csv"))
    save(root/"audit/detector_p0_receipt.json",receipt)
    print({k:v for k,v in receipt.items() if k!="inputs"})
if __name__=="__main__":
    p=argparse.ArgumentParser()
    p.add_argument("--root",required=True,type=Path)
    run(p.parse_args().root.resolve())
