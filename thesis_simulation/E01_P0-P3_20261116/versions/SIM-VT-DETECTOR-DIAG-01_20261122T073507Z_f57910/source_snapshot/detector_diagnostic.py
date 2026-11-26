"""One forward per archived exposure with passive taps at the native predictor interfaces."""
import argparse
from collections import defaultdict
from contextlib import ExitStack
import csv
import hashlib
import inspect
import json
import os
from pathlib import Path
import sys
import time
from unittest.mock import patch

PARENT_NAME = "SIM-VT-M3-REAPPEAR-01_20261122T055733Z_d27877"
CV_NAME = "SIM-VT-CONTACT-VISION-01_20261122T070848Z_348bd2"
ROI_NAME = "SIM-E03-B-VT-01-ROI_20261119T040556Z_12de62"

def h(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()

def obj(path):
    return json.loads(path.read_text())

def save(path, payload):
    with path.open("x", encoding="utf-8") as f:
        json.dump(payload,f,indent=2,ensure_ascii=False,allow_nan=False)
        f.write("\n")

def write_csv(path, rows):
    with path.open("x",encoding="utf-8-sig",newline="") as f:
        writer=csv.DictWriter(f,fieldnames=list(rows[0]))
        writer.writeheader()
        writer.writerows(rows)

def init(root):
    parent=root.parent/PARENT_NAME
    cfg=obj(parent/"configs/observation_vision.json")
    manifest={r.split("  ",1)[1]:r.split("  ",1)[0] for r in (parent/"SHA256SUMS").read_text().splitlines()}
    assert h(parent/"configs/observation_vision.json")==manifest["configs/observation_vision.json"]
    sys.path[:0]=[str(parent/"source/worktree"),cfg["python_user_site"],str(root/"source_snapshot")]
    import mpl_toolkits
    mpl_toolkits.__path__=[str(Path(cfg["python_user_site"])/"mpl_toolkits")]+list(mpl_toolkits.__path__)
    os.environ.update(YOLO_OFFLINE="true",YOLO_AUTOINSTALL="false",YOLO_VERBOSE="false",
                      PIP_NO_INDEX="1",WANDB_MODE="disabled",HF_HUB_OFFLINE="1",OPENBLAS_NUM_THREADS="1",
                      OMP_NUM_THREADS="2",MKL_NUM_THREADS="2",NUMEXPR_NUM_THREADS="1")
    from simulation_validation import observation_pilot_vision as parent_vision
    parent_vision.use_local_caches(root/"results/diagnostics")
    return parent,cfg,parent_vision

def trace_type():
    import numpy as np
    from detector_frozen_roi_trace import FrozenTrace
    # Reuse the original segmentation/wrapper taps. Read output identities
    # from native NMS return rows without requesting its optional index channel.
    class NativeTrace(FrozenTrace):
        def _nms(self,*args,**kwargs):
            bound=inspect.signature(self.original_nms).bind(*args,**kwargs)
            bound.apply_defaults()
            b=bound.arguments
            assert b["nc"]==1 and b["conf_thres"]==.50 and b["iou_thres"]==.45
            assert b["classes"] is None and not any(b[k] for k in ("end2end","rotated","multi_label","return_idxs","labels"))
            raw=b["prediction"]
            tensor=raw[0] if isinstance(raw,(tuple,list)) else raw
            assert tensor.ndim==3 and tensor.shape[0]==1 and tensor.shape[1]>5 and not self.nms_trace
            raw=tensor[0].detach().cpu().numpy().T.copy()
            boxes=raw[:,:4]
            score=raw[:,4]
            cof=raw[:,5:]
            assert np.isfinite(score).all() and (score>=0).all() and (score<=1).all()
            valid=np.isfinite(boxes).all(axis=1) & (boxes[:,2:]>0).all(axis=1)
            ids=np.arange(len(raw),dtype=np.int64)
            admitted=np.flatnonzero(score>.50)
            tic=time.monotonic_ns()
            out=self.original_nms(*args,**kwargs)
            elapsed=time.monotonic_ns()-tic
            rows=out[0].detach().cpu().numpy().copy()
            selected=[]
            xyxy=np.c_[boxes[:,:2]-boxes[:,2:]/2,boxes[:,:2]+boxes[:,2:]/2]
            for row in rows:
                subset=admitted[(score[admitted]==row[4]) & np.all(cof[admitted]==row[6:],axis=1)
                                  & np.all(np.isclose(xyxy[admitted],row[:4],rtol=1e-5,atol=2e-4),axis=1)]
                assert len(subset)==1 and row[5]==0
                selected.append(subset[0])
            assert len(admitted)<=b["max_nms"] and len(rows)<b["max_det"]
            kept=np.asarray(selected,dtype=np.int64)
            self.arrays.update(candidate_index=ids,candidate_xywh_model_px=boxes,class_probabilities=score[:,None],
                class_id=np.zeros_like(ids),finite_decode=valid,confidence_pass=score>.50,class_pass=np.ones_like(valid),
                nms_limit_pass=score>.50,nms_kept_ids=kept,nms_kept_xyxy_conf_class_model_px=rows[:,:6],
                mask_coefficients=cof)
            self.nms_trace=dict(raw_tensor_shape_bcn=list(tensor.shape),decoded_rows=len(raw),
                finite_positive_area_rows=int(valid.sum()),max_class_probability=float(score.max()),
                objectness="unavailable; head exposes xywh, sigmoid class probabilities and mask coefficients",
                after_conf=len(admitted),after_engine_class_filter=len(admitted),after_nms=len(rows),
                nms_discarded=len(admitted)-len(rows),nms_kept_ids=kept.tolist(),nms_input_ids=admitted.tolist(),
                confidence_threshold_strict_gt=.50,iou_threshold=.45,native_nms_ns=elapsed,
                return_idxs=False,mask_coefficients_per_candidate=int(cof.shape[1]))
            return out

    return NativeTrace

def observed_time(stack, events, owner, name, key):
    original=getattr(owner,name)
    def measured(*args,**kwargs):
        a=time.monotonic_ns()
        try:
            return original(*args,**kwargs)
        finally:
            events[key].append((a,time.monotonic_ns()))
    stack.enter_context(patch.object(owner,name,measured))

def run(root):
    parent,cfg,vision=init(root)
    import numpy as np
    from ultralytics.engine.predictor import BasePredictor
    from ultralytics.models.yolo.segment.predict import SegmentationPredictor
    from ultralytics.nn.autobackend import AutoBackend
    from ultralytics.utils import ops
    from ultralytics.nn.tasks import BaseModel
    with (root/"configs/fixed_exposures.json").open() as f: plan=json.load(f)
    fids=plan["positive_reference_ids"]+plan["negative_reference_ids"]
    assert len(set(fids))==len(fids)==24
    save_root=root/"results/diagnostics"
    c=vision.InferenceConsumer(cfg,parent)
    meta=dict(c.detector.provenance)
    meta["model_load_ns"]=c.model_load_ns
    assert {str(k):v for k,v in meta["class_map"].items()}=={"0":"carton"}
    assert meta["parameters"]==dict(conf=.50,iou=.45,imgsz=640,device="cpu",target_class="carton",expected_task="segment",require_instance_mask=True)
    assert meta["model_task"]=="segment" and meta["weight_sha256"]==h(Path(meta["weight_path"]))
    meta["nms_signature"]=str(inspect.signature(__import__("ultralytics.utils.nms",fromlist=["non_max_suppression"]).non_max_suppression))
    meta["runtime_sources"]={inspect.getfile(k):h(Path(inspect.getfile(k))) for k in (BasePredictor,SegmentationPredictor,AutoBackend,ops,BaseModel)}
    save(root/"audit/detector_environment.json",meta)
    vis=parent/"raw/contact_attempt_001/vision"
    frames={r["frame_id"]:r for r in map(json.loads,(vis/"frames.jsonl").read_text().splitlines())}
    old={r["frame_id"]:r for r in map(json.loads,(vis/"detections.jsonl").read_text().splitlines())}
    cvextra=obj(root.parent/CV_NAME/"raw_replay/B/extra_detection.json")["result"]
    support=np.load(vis/"depth_support.npy",allow_pickle=False)
    Tracer=trace_type()
    stages=[]
    times=[]
    array_paths=[]
    with (root/"detector_candidates.csv").open("x",encoding="utf-8-sig",newline="") as cf:
        writer=csv.writer(cf)
        writer.writerow(["frame_id","candidate_index","class_id","carton_score","x1","y1","x2","y2","finite_decode","conf_pass","nms_kept"])
        for i in fids:
            f=frames[i];rgb=vis/f["rgb_path"]; dp=vis/f["depth_path"]
            assert h(rgb)==f["rgb_sha256"] and h(dp)==f["depth_sha256"] and h(vis/"depth_support.npy")==f["support_sha256"]
            depth=np.load(dp,allow_pickle=False)
            clocks=defaultdict(list)
            with ExitStack() as stack:
                for owner,name,k in [(c.cv2,"imread","decode"),(BasePredictor,"preprocess","preprocess"),
                                     (BasePredictor,"inference","inference"),(SegmentationPredictor,"postprocess","postprocess"),
                                     (AutoBackend,"warmup","warmup"),(AutoBackend,"forward","backend_forward"),
                                     (BaseModel,"forward","model_forward"),(ops,"process_mask","prototype_mask"),
                                     (ops,"process_mask_native","prototype_mask"),(c.detector.delegate,"_instance_mask","wrapper_mask_restore"),
                                     (c.perception,"prediction_depth","prediction_depth")]:
                    observed_time(stack,clocks,owner,name,k)
                with Tracer(c.detector) as tr:
                    call_start=time.monotonic_ns()
                    rec,mask=c.infer(rgb,depth,support,f["camera_intrinsics"],True)
                    call_end=time.monotonic_ns()
                    assert rec["status"] in ("no_detection","qualified_anchor","accepted_mask_quality_failed"),rec
                    info,arr=tr.finish(rec["detector"],mask)
            assert len(clocks["inference"])==1 and len(clocks["backend_forward"])>=1
            nms=info["native_nms"]
            shape=info["native_segmentation"]["actual_detector_raster_hw"]
            maskpath=None
            if mask is not None:
                maskpath="results/diagnostics/f%06d_accepted_mask.npy"%i
                np.save(root/maskpath,mask,allow_pickle=False)
            ap=save_root/("f%06d.npz"%i)
            np.savez_compressed(ap,**arr)
            array_paths.append(ap)
            kept=set(arr["nms_kept_ids"].tolist())
            for j,(sc,box,ok,cp) in enumerate(zip(arr["class_probabilities"][:,0],arr["candidate_xyxy_local_clipped"],arr["finite_decode"],arr["confidence_pass"])):
                writer.writerow((i,j,0,repr(float(sc)),*(repr(float(x)) for x in box),int(ok),int(cp),int(j in kept)))
            reference=old[i] if old[i]["scheduled"] else cvextra if i==1391 else None
            same=None
            if reference is not None:
                same=(rec["status"]==reference["status"] and rec["detector"]==reference["detector"]
                      and rec["model_output_counts"]==reference["model_output_counts"]
                      and rec["accepted_detector_anchor"]==reference["accepted_detector_anchor"])
                if mask is not None and old[i].get("mask"):
                    same=same and h(root/maskpath)==old[i]["mask"]["sha256"]
            stage=info["terminal_detector_stage"]
            if rec["frozen_accepted"] and not rec["accepted_detector_anchor"]:stage="receiver_depth_rejection"
            top=int(arr["class_probabilities"][:,0].argmax())
            stages.append(dict(frame_id=i,source_step=f["source_step"],simulation_time=f["source_time_s"],
                historical_scheduled=old[i]["scheduled"],historical_status=old[i]["status"],
                reference_exactly_reproduced=same,reference_origin="historical_regular" if old[i]["scheduled"] else "CV_extra" if i==1391 else "no_reference",
                diagnostic_call=True,forward_count=len(clocks["model_forward"]),decoded_candidates=nms["decoded_rows"],
                finite_decode=nms["finite_positive_area_rows"],max_carton_score=nms["max_class_probability"],top_candidate_index=top,
                objectness="unavailable",after_conf=nms["after_conf"],nms_input=nms["after_engine_class_filter"],
                after_nms=nms["after_nms"],nms_suppressed=nms["nms_discarded"],
                nonempty_native_masks=info["native_segmentation"]["after_nonempty_native_masks"],
                wrapper_accepted=rec["frozen_accepted"],legal_anchor=rec["accepted_detector_anchor"],status=rec["status"],
                terminal_stage=stage,prediction_depth_valid_ratio=(rec["prediction_depth"] or {}).get("valid_depth_ratio"),
                accepted_mask_path=maskpath,model_h=shape[0],model_w=shape[1],array_path=str(ap.relative_to(root))))
            row=dict(frame_id=i,model_instance_first_predict=(i==fids[0]),call_start_ns=call_start,call_end_ns=call_end,diagnostic_call_ms=(call_end-call_start)/1e6,
                native_nms_ms=nms["native_nms_ns"]/1e6,warmup_model_forward_count=sum(a>=s and b<=e for s,e in clocks["warmup"] for a,b in clocks["model_forward"]))
            for key in ("decode","preprocess","inference","postprocess","warmup","backend_forward","model_forward","prototype_mask","wrapper_mask_restore","prediction_depth"):
                entries=clocks.get(key,[])
                row[key+"_calls"]=len(entries)
                row[key+"_ms"]=sum(e-s for s,e in entries)/1e6 if entries else None
            times.append(row)
            save(save_root/("f%06d_trace.json"%i),dict(native=info,result=rec,timing=row))
            print(i,stage,nms["max_class_probability"],same,flush=True)
    write_csv(root/"detector_stage_audit.csv",stages)
    write_csv(save_root/"timing.csv",times)
    files=[p for p in save_root.glob("*") if p.is_file()]+[root/"detector_candidates.csv",root/"detector_stage_audit.csv",root/"configs/fixed_exposures.json",
         root/"source_snapshot/detector_diagnostic.py",root/"source_snapshot/detector_frozen_roi_trace.py",root/"audit/detector_environment.json"]
    save(root/"audit/detector_prediction_seal.json",dict(status="SEALED_BEFORE_INDEPENDENT_SCORING",frame_ids=fids,
         calls=len(stages),exposure_forwards=sum(t["inference_calls"] for t in times),all_model_forwards=sum(t["model_forward_calls"] for t in times),
         warmup_method_calls=sum(t["warmup_calls"] for t in times),warmup_model_forwards=sum(t["warmup_model_forward_count"] for t in times),
         same_as_historical_reference=sum(r["reference_exactly_reproduced"] is True for r in stages),
         disagreement_ids=[r["frame_id"] for r in stages if r["reference_exactly_reproduced"] is False],supervision_accessed=False,
         files={str(p.relative_to(root)):h(p) for p in files}))
if __name__=="__main__":
    parser=argparse.ArgumentParser()
    parser.add_argument("--root",required=True,type=Path)
    run(parser.parse_args().root.resolve())
