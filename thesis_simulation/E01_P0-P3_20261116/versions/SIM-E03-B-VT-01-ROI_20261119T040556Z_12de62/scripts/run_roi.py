"""Trace full-image candidates, score them offline, then run one fixed paired crop."""
import argparse
from collections import Counter
import csv
import importlib.util
from pathlib import Path
import os
import sys

import numpy as np

from plan_roi import E02, B, inventory, mount, need, now, read, rows, sha, verify, write
from vt_roi_trace import FrozenTrace


def csv_write(path, records):
    with path.open("x", newline="", encoding="utf-8") as f:
        w=csv.DictWriter(f,fieldnames=list(records[0]))
        w.writeheader()
        w.writerows(records)


def load_contract(root):
    p=root/"configs/frozen_frame_and_roi_plan.json"
    need(sha(p)==(root/"audit/frozen_plan.sha256").read_text().split()[0],"Predeclared configuration changed")
    cfg=read(p)
    for src in [*cfg["parent_archive"].values(),cfg["frozen_perception_code"],cfg["frozen_carton_model"]]:
        need(sha(src["path"])==src["sha256"],"Frozen source changed: "+src["path"])
    geometry=root/"configs/wrist_roi_geometry.json"
    need(read(geometry)["selected_roi_xyxy_half_open"]==cfg["roi"]["xyxy_half_open_full_raster"],
         "Independent ROI rule no longer matches plan")
    return cfg


def detector_runtime(root, cfg):
    runtime=root/"logs/inference_runtime"
    runtime.mkdir()
    os.chdir(runtime)
    for env,subdir in (("YOLO_CONFIG_DIR","yolo"),("XDG_CACHE_HOME","cache"),
                       ("MPLCONFIGDIR","mpl"),("TORCH_HOME","torch")):
        p=runtime/subdir
        p.mkdir()
        os.environ[env]=str(p)
    os.environ["YOLO_OFFLINE"]="true"
    spec=importlib.util.spec_from_file_location("frozen_e01",cfg["frozen_perception_code"]["path"])
    module=importlib.util.module_from_spec(spec)
    sys.modules[spec.name]=module
    spec.loader.exec_module(module)
    detector=module.FrozenDetector(root)
    for k in ("weight_sha256","wrapper_sha256","parameters","torch_version","ultralytics_version","opencv_version"):
        need(detector.provenance[k]==cfg["frozen_detector"][k],"Frozen implementation changed: "+k)
    need({str(k):v for k,v in detector.provenance["class_map"].items()} == cfg["frozen_detector"]["class_map"],
         "Frozen class mapping changed")
    return module,detector


def compare_plain(frozen, instrumented):
    d0,m0=frozen
    d1,m1=instrumented
    if d0 is None or d1 is None:
        return d0 is None and d1 is None and m0 is None and m1 is None
    return (np.array_equal(m0,m1) and d0["confidence"]==d1["confidence"]
            and tuple(d0["bbox"])==tuple(d1["bbox"]) and d0["class_id"]==d1["class_id"])


def image_input(root, detector, frame, branch, rectangle):
    path=root/frame["images"]["rgb_path"]["released"]
    for f in frame["images"].values():
        need(sha(root/f["released"])==f["sha256"],"Sensor input copy changed")
    shape=(489,653)
    if branch=="A":
        return path,shape
    x0,y0,x1,y1=rectangle
    cv=detector.cv2
    raw=cv.imread(str(path),cv.IMREAD_COLOR)
    need(raw is not None and raw.shape==(*shape,3),"Unexpected original image")
    crop=np.ascontiguousarray(raw[y0:y1,x0:x1])
    path=root/"datasets/crop"/(frame["key"]+".png")
    need(not path.exists() and cv.imwrite(str(path),crop),"Cannot archive lossless crop")
    need(np.array_equal(cv.imread(str(path),cv.IMREAD_COLOR),crop),"Crop PNG changed pixel data")
    return path,crop.shape[:2]


def trace_call(root, module, detector, frame, branch, rectangle):
    rgb,shape=image_input(root,detector,frame,branch,rectangle)
    with FrozenTrace(detector) as trace:
        det,mask=detector.predict(rgb,shape)
    summary,vectors=trace.finish(det,mask)
    key=frame["key"]
    directory=root/"datasets/prediction"/branch/key
    directory.mkdir(parents=True)
    x0,y0,x1,y1=rectangle if branch=="B" else [0,0,653,489]
    shift=np.array([x0,y0,x0,y0],dtype=np.float32)
    vectors["candidate_xyxy_original_clipped"]=vectors["candidate_xyxy_local_clipped"]+shift
    np.savez_compressed(directory/"candidate_trace.npz",**vectors)
    mask_path=None
    prediction_depth=None
    box=None
    if mask is not None:
        need(mask.shape==(y1-y0,x1-x0),"Unexpected returned mask raster")
        full=np.zeros((489,653),dtype=bool)
        full[y0:y1,x0:x1]=mask
        need(full.sum()==mask.sum(),"Mask translation lost pixels")
        mask_path=directory/"predicted_mask_original.npy"
        np.save(mask_path,full,allow_pickle=False)
        depth=np.load(root/frame["images"]["depth_path"]["released"],allow_pickle=False)
        support=np.load(root/frame["images"]["depth_support_mask"]["released"],allow_pickle=False)
        prediction_depth=module.prediction_depth(depth,support,full,frame["camera_intrinsics"])
        bx,by,bw,bh=det["bbox"]
        box=[bx+x0,by+y0,bw,bh]
    record={"branch":branch,"frame_key":key,"frame_id":frame["frame_id"],
        "trial":frame["trial"],"source_group":frame["source_group"],"source_step":frame["source_step"],
        "source_time_s":frame["source_time_s"],"rgb_actually_used":rgb.relative_to(root).as_posix(),
        "rgb_input_sha256":sha(rgb),"frozen_acceptance":summary["accepted"],"confidence":det["confidence"] if det else None,
        "bbox_xywh_original":box,"bbox_xywh_detector_input":list(det["bbox"]) if det else None,
        "mask_original":mask_path.relative_to(root).as_posix() if mask_path else None,
        "prediction_depth":prediction_depth,**summary}
    write(directory/"trace.json",record)
    return (det,mask),record


def seal_branch(root, branch, records):
    d=root/"datasets/prediction"/branch
    hashes={f.relative_to(root).as_posix():sha(f) for f in sorted(d.rglob("*")) if f.is_file()}
    for r in records:
        hashes[r["rgb_actually_used"]]=r["rgb_input_sha256"]
    receipt={"stage":branch,"seal_time_utc":now(),"actual_instrumented_calls":len(records),
             "supervision_read_during_prediction":False,"file_sha256":hashes}
    write(root/f"audit/{branch}_prediction_before_supervision.json",receipt)
    return receipt


def verify_seal(root, branch):
    sealed=read(root/f"audit/{branch}_prediction_before_supervision.json")
    for path,digest in sealed["file_sha256"].items():
        need(sha(root/path)==digest,"A/B observation or trace changed after seal")
    return sealed


def gt_source(frame, inv):
    trial,fid=frame["trial"],frame["frame_id"]
    annotation_file=Path(frame["annotation_index"]["path"])
    annotation=rows(annotation_file)[fid]
    gt_source=verify(E02/annotation["gt_visible_mask"],E02,inv)
    return annotation,gt_source


def candidate_box_iou(boxes, gt):
    ys,xs=np.nonzero(gt)
    if not len(xs):
        return np.zeros(len(boxes),dtype=float)
    tight=np.array([xs.min(),ys.min(),xs.max()+1,ys.max()+1],dtype=float)
    intersection_size=np.maximum(0,np.minimum(boxes[:,2:],tight[2:])-
                                   np.maximum(boxes[:,:2],tight[:2]))
    intersection=np.prod(intersection_size,axis=1)
    area=np.prod(np.maximum(0,boxes[:,2:]-boxes[:,:2]),axis=1)
    union=area+(tight[2]-tight[0])*(tight[3]-tight[1])-intersection
    return np.divide(intersection,union,out=np.zeros_like(intersection),where=union>0)


def score(root,cfg,branch):
    verify_seal(root,branch)
    output=[]
    inv=inventory(E02)
    x0,y0,x1,y1=cfg["roi"]["xyxy_half_open_full_raster"]
    for frame in cfg["frames"]:
        d=root/"datasets/prediction"/branch/frame["key"]
        obs=read(d/"trace.json")
        annotation,gt=gt_source(frame,inv)
        target=np.load(gt["path"],allow_pickle=False).astype(bool)
        need(target.shape==(489,653),"Frozen supervision raster differs")
        with np.load(d/"candidate_trace.npz",allow_pickle=False) as a:
            iou=candidate_box_iou(a["candidate_xyxy_original_clipped"],target)
            matches=np.flatnonzero((iou>=cfg["raw_candidate_target_iou"]) & a["finite_decode"])
            class_p=a["class_probabilities"][:,0]
            best=int(matches[np.argmax(class_p[matches])]) if len(matches) else None
            pass_conf=int(np.count_nonzero(a["confidence_pass"][matches]))
            class_kept=int(np.count_nonzero(a["nms_limit_pass"][matches]))
            nms_kept=int(np.count_nonzero(np.isin(a["nms_kept_ids"],matches)))
            seg_kept=int(np.count_nonzero(np.isin(a["segment_kept_ids"],matches)))
            best_all=int(np.argmax(class_p))
            nms=obs["native_nms"]
            depth=(obs["prediction_depth"] or {}).get("valid_depth_ratio")
            mask_iou=None
            if obs["mask_original"]:
                pred=np.load(root/obs["mask_original"],allow_pickle=False)
                mask_iou=float(np.count_nonzero(pred&target)/max(1,np.count_nonzero(pred|target)))
            accepted=obs["frozen_acceptance"]
            target_match=mask_iou is not None and mask_iou>=cfg["accepted_mask_target_iou"]
            depth_pass=depth is not None and depth>=cfg["prediction_depth_diagnostic_fraction"]
            qualified=bool(accepted and target_match and depth_pass)
            if qualified:
                target_gate="qualified"
            elif accepted:
                target_gate="accepted_mask_target_mismatch" if not target_match else "accepted_mask_depth_below_or_unavailable"
            elif not len(matches):
                target_gate="target_candidate_indeterminate"
            elif pass_conf==0:
                target_gate="target_box_compatible_but_below_confidence"
            elif class_kept==0:
                target_gate="target_box_compatible_but_native_class_filtered"
            elif nms_kept==0:
                target_gate="target_box_compatible_but_nms_removed"
            elif seg_kept==0:
                target_gate="target_box_compatible_but_mask_generation_removed"
            else:
                target_gate="target_box_compatible_but_wrapper_not_accepted"
            output.append({"branch":branch,"trial":frame["trial"],"source_group":frame["source_group"],"frame_id":frame["frame_id"],
                "source_step":frame["source_step"],"source_time_s":frame["source_time_s"],"role":frame["role"],
                "original_detection_status":frame["original_detect_status"],
                "offline_contact":annotation["contact_state_gt"],"offline_target_visible_pixels":int(target.sum()),
                "offline_target_visible_fraction_inside_roi":float(target[y0:y1,x0:x1].sum()/max(1,target.sum())),
                "offline_visible_mask_original_sha256":gt["sha256"],
                "decoded_candidate_rows":nms["decoded_rows"],"finite_positive_area_candidates":nms["finite_positive_area_rows"],
                "maximum_carton_probability":float(class_p[best_all]),"max_prob_bbox_visible_target_iou":float(iou[best_all]),
                "after_conf":nms["after_conf"],"after_engine_class_filter":nms["after_engine_class_filter"],
                "after_nms":nms["after_nms"],"after_nonempty_engine_masks":obs["native_segmentation"]["after_nonempty_native_masks"],
                "after_wrapper_class_box":sum(r["wrapper_candidate_present"] for r in obs["wrapper_results"]),
                "after_wrapper_consistent_mask":sum(r["wrapper_candidate_mask_consistent"] is True for r in obs["wrapper_results"]),
                "box_geometry_compatible_candidates":len(matches),
                "best_compatible_carton_probability":float(class_p[best]) if best is not None else None,
                "best_compatible_target_box_iou":float(iou[best]) if best is not None else None,
                "compatible_candidates_after_conf":pass_conf,"compatible_candidates_after_engine_class":class_kept,
                "compatible_candidates_after_nms":nms_kept,"compatible_candidates_after_mask":seg_kept,
                "terminal_detector_stage":obs["terminal_detector_stage"],"offline_target_diagnostic":target_gate,
                "frozen_accepted":accepted,"accepted_confidence":obs["confidence"],
                "mask_target_iou":mask_iou,"mask_target_match_offline":target_match,
                "predicted_support_depth_fraction":depth,"depth_diagnostic_pass":depth_pass,
                "depth_status":"no_prediction_mask" if not obs["mask_original"] else "prediction_depth_unavailable" if depth is None
                               else "pass" if depth_pass else "below_diagnostic_threshold",
                "qualified":qualified,"prediction_mask":obs["mask_original"],
                "detector_input_hw":"x".join(str(v) for v in obs["native_segmentation"]["actual_detector_raster_hw"]),
                "trace":(d/"trace.json").relative_to(root).as_posix()})
    csv_write(root/"datasets/supervision"/f"{branch}_candidate_stages.csv",output)
    write(root/"datasets/supervision"/f"{branch}_candidate_stages.json",output)
    return output


def pair(root,cfg,aa,bb):
    keys=("trial","source_group","frame_id","source_step","source_time_s","role","offline_contact",
          "offline_target_visible_pixels","offline_target_visible_fraction_inside_roi","original_detection_status")
    props=("terminal_detector_stage","offline_target_diagnostic","frozen_accepted","qualified",
           "accepted_confidence","mask_target_iou","mask_target_match_offline","depth_status",
           "predicted_support_depth_fraction","prediction_mask","maximum_carton_probability",
           "best_compatible_carton_probability","after_conf","after_nms","trace")
    table=[]
    counts={}
    for a,b in zip(aa,bb):
        need(all(a[k]==b[k] for k in keys),"Pair identity differs")
        c={k:a[k] for k in keys}
        x,y=a["qualified"],b["qualified"]
        c["qualified_transition"]=("qualified_to_qualified" if y else "qualified_to_not_qualified") if x else (
            "not_qualified_to_qualified" if y else "not_qualified_to_not_qualified")
        for branch,data in (("A",a),("B",b)):
            c.update({branch+"_"+k:data[k] for k in props})
        table.append(c)
        using_group=counts.setdefault(a["source_group"],{"trial":a["trial"],"all":Counter(),"contact_only":Counter()})
        using_group["all"][c["qualified_transition"]]+=1
        if c["offline_contact"]!="none":
            using_group["contact_only"][c["qualified_transition"]]+=1
    pairs=[]
    pair_inputs={}
    for trial in sorted({r["trial"] for r in table}):
        src=B/"physics_truth"/trial/"steps.jsonl"
        pair_inputs[trial]=verify(src,E02,inventory(E02))
        physical=rows(src)
        subset=[r for r in table if r["trial"]==trial]
        for a,b in zip(subset,subset[1:]):
            if b["frame_id"]!=a["frame_id"]+1:
                continue
            segment=physical[a["source_step"]:b["source_step"]+1]
            if all(r["contact_state_gt"]!="none" for r in segment):
                pairs.append({"trial":trial,"source_group":a["source_group"],"frame_ids":[a["frame_id"],b["frame_id"]],
                              "source_times_s":[a["source_time_s"],b["source_time_s"]],
                              "continuous_original_physical_contact":True,
                              "A_both_qualified":a["A_qualified"] and b["A_qualified"],
                              "B_both_qualified":a["B_qualified"] and b["B_qualified"]})
    csv_write(root/"results/paired_A_B_by_frame.csv",table)
    status={"paired_frames":len(table),"contact_frames":sum(t["offline_contact"]!="none" for t in table),
            "independent_physical_groups":len(counts),"group_counts":counts,
            "adjacent_contact_exposure_checks":pairs,"clock_and_contact_sources":pair_inputs,
            "no_roi_development_groups":cfg["roi"]["no_development_physical_source_groups"],
            "A_qualified":sum(r["A_qualified"] for r in table),"B_qualified":sum(r["B_qualified"] for r in table),
            "A_accepted":sum(r["A_frozen_accepted"] for r in table),"B_accepted":sum(r["B_frozen_accepted"] for r in table),
            "A_contact_qualified":sum(r["A_qualified"] and r["offline_contact"]!="none" for r in table),
            "B_contact_qualified":sum(r["B_qualified"] and r["offline_contact"]!="none" for r in table),
            "A_contact_terminal_stages":Counter(r["A_terminal_detector_stage"] for r in table if r["offline_contact"]!="none"),
            "A_contact_target_diagnostics":Counter(r["A_offline_target_diagnostic"] for r in table if r["offline_contact"]!="none"),
            "B_contact_target_diagnostics":Counter(r["B_offline_target_diagnostic"] for r in table if r["offline_contact"]!="none"),
            "new_detector_calls":23,"new_physical_trials":0,"new_mj_steps":0,
            "carton_dynamic_admission":"NOT_ENTERED","formal_m0_m6":"HOLD",
            "scope":"offline candidate and fixed ROI diagnosis, with original full-size depth and visible-mask scoring"}
    write(root/"results/roi_summary.json",status)
    print(status)


def main(root):
    mount(root)
    cfg=load_contract(root)
    p,detector=detector_runtime(root,cfg)
    write(root/"audit/frozen_runtime.json",detector.provenance)
    rect=cfg["roi"]["xyxy_half_open_full_raster"]
    controls=[f for f in cfg["frames"] if f["trial"]=="view_contact_01" and f["frame_id"] in (95,159,168)]
    plain={f["key"]:detector.predict(root/f["images"]["rgb_path"]["released"],(489,653)) for f in controls}
    observations=[]
    integrity=[]
    for f in cfg["frames"]:
        pair0,record=trace_call(root,p,detector,f,"A",rect)
        observations.append(record)
        if f["key"] in plain:
            original=rows(Path(f["original_prediction_index"]["path"]))[f["frame_id"]]
            det,mask=pair0
            expected_match=(det is None and mask is None and original["detection_status"]=="no_detection")
            if original["detection_status"]=="detected":
                source=verify(E02/original["predicted_mask"],E02,inventory(E02))
                expected_match=det is not None and mask is not None and (
                    abs(det["confidence"]-original["confidence"])<1e-6 and
                    np.array_equal(mask,np.load(source["path"],allow_pickle=False).astype(bool)))
            integrity.append({"frame_id":f["frame_id"],"plain_vs_logged_exact":compare_plain(plain[f["key"]],pair0),
                              "frozen_archive_match":bool(expected_match),"logged_stage":record["terminal_detector_stage"]})
    write(root/"audit/nonintrusive_controls.json",integrity)
    need(len(integrity)==3 and all(i["plain_vs_logged_exact"] and i["frozen_archive_match"] for i in integrity),
         "Instrumented pipeline changes original acceptance")
    seal_branch(root,"A",observations)
    aa=score(root,cfg,"A")
    print("A candidate diagnostic sealed and scored",flush=True)
    observations=[trace_call(root,p,detector,f,"B",rect)[1] for f in cfg["frames"]]
    seal_branch(root,"B",observations)
    bb=score(root,cfg,"B")
    pair(root,cfg,aa,bb)


if __name__=="__main__":
    cli=argparse.ArgumentParser(description=__doc__)
    cli.add_argument("--root",type=Path,required=True)
    main(cli.parse_args().root)
