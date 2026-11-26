"""Post-capture, offline only. Predict seals full-frame model outputs before a separate scoring invocation."""
import argparse
from collections import defaultdict
from contextlib import ExitStack
import csv
import hashlib
import importlib
import json
from pathlib import Path
import sys
import time

DIAG = "SIM-VT-DETECTOR-DIAG-01_20261122T073507Z_f57910"
PARENT = "SIM-VT-M3-REAPPEAR-01_20261122T055733Z_d27877"

def digest(p):
    return hashlib.sha256(p.read_bytes()).hexdigest()

def check(test,reason):
    if not test:
        raise ValueError(reason)

def read(p):
    return json.loads(p.read_text())

def save(p,value):
    with p.open("x",encoding="utf-8") as f:
        json.dump(value,f,indent=2,ensure_ascii=False,allow_nan=False)
        f.write("\n")

def table(p,rows):
    with p.open("x",encoding="utf-8-sig",newline="") as f:
        w=csv.DictWriter(f,list(rows[0]))
        w.writeheader()
        w.writerows(rows)

def linked(base,name,sealed):
    p=(base/name).resolve(strict=True)
    check(base in p.parents and p.is_file() and digest(p)==sealed,"file outside source or hash mismatch: "+str(p))
    return p

def manifest(base):
    return {line.split("  ",1)[1]:line[:64] for line in (base/"SHA256SUMS").read_text().splitlines()}

def load_api(root):
    archive=root.parent/DIAG
    sums=manifest(archive)
    for n in ["detector_diagnostic","detector_frozen_roi_trace"]:
        k="source_snapshot/"+n+".py"
        linked(archive,k,sums[k])
    sys.path.insert(0,str(archive/"source_snapshot"))
    api=importlib.import_module("detector_diagnostic")
    (root/"results/diagnostics").mkdir(exist_ok=True)
    parent,cfg,vision=api.init(root)
    return api,parent,cfg,vision

def formal_inputs(root,path,sha):
    p=linked(root,path,sha)
    data=read(p)
    rows=data["frames"]
    check(isinstance(data["run_id"],str) and data["run_id"].startswith(root.name),"wrong physical source")
    check([r["pose"] for r in rows]==["A"]*3+["B"]*3,"six predesignated A,A,A,B,B,B required")
    check(len(set(r["frame_id"] for r in rows))==6,"duplicate frame IDs")
    steps=[int(r["source_step"]) for r in rows]
    times=[float(r["source_time_s"]) for r in rows]
    check(steps==sorted(set(steps)) and all(a<b for a,b in zip(times,times[1:])),"nonunique or unordered source steps/times")
    for r in rows:
        check(r.get("run_id",data["run_id"])==data["run_id"] and r.get("regular_sample",True) is True,"source or exposure mismatch")
        for key in ("rgb","depth","support"):
            r[key+"_resolved"]=linked(root/"raw/vision",r[key+"_path"],r[key+"_sha256"])
    check(len(set(r["rgb_resolved"] for r in rows))==6 and len(set(r["depth_resolved"] for r in rows))==6,"duplicate formal file identity")
    return data,rows

def historical_warmup(parent):
    # One predesignated archived exposure; separate source, never a formal sample.
    vis=parent/"raw/contact_attempt_001/vision"
    sums=manifest(parent)
    path=linked(parent,"raw/contact_attempt_001/vision/frames.jsonl",sums["raw/contact_attempt_001/vision/frames.jsonl"])
    row=next(json.loads(s) for s in path.read_text().splitlines() if json.loads(s)["frame_id"]==411)
    for key in ("rgb","depth","support"):
        p=linked(vis,row[key+"_path"],row[key+"_sha256"])
        check(sums[str(p.relative_to(parent))]==row[key+"_sha256"],"warmup hash mismatch")
        row[key+"_resolved"]=p
    return row

def one_call(consumer,api,tracer,row,folder,ordinal):
    import numpy as np
    from ultralytics.engine.predictor import BasePredictor
    from ultralytics.models.yolo.segment.predict import SegmentationPredictor
    from ultralytics.nn.autobackend import AutoBackend
    from ultralytics.nn.tasks import BaseModel
    from ultralytics.utils import ops
    stages=((consumer.cv2,"imread","decode"),(BasePredictor,"preprocess","preprocess"),
            (BasePredictor,"inference","inference"),(SegmentationPredictor,"postprocess","postprocess"),
            (AutoBackend,"warmup","internal_warmup"),(AutoBackend,"forward","backend_forward"),
            (BaseModel,"forward","model_forward"),(ops,"process_mask","prototype_mask"),
            (ops,"process_mask_native","prototype_mask"),(consumer.detector.delegate,"_instance_mask","wrapper_mask_restore"),
            (consumer.perception,"prediction_depth","prediction_depth"))
    clocks=defaultdict(list)
    start=time.monotonic_ns()
    depth=np.load(row["depth_resolved"],allow_pickle=False)
    support=np.load(row["support_resolved"],allow_pickle=False)
    end=time.monotonic_ns()
    intrinsics=row["camera_intrinsics"]
    check(depth.shape==support.shape==(intrinsics["height"],intrinsics["width"]),"full depth/support geometry")
    with ExitStack() as stack:
        for owner,name,key in stages:
            api.observed_time(stack,clocks,owner,name,key)
        with tracer(consumer.detector) as trace:
            tic=time.monotonic_ns()
            rec,mask=consumer.infer(row["rgb_resolved"],depth,support,intrinsics,True)
            toc=time.monotonic_ns()
            if rec["status"] not in {"qualified_anchor","accepted_mask_quality_failed","no_detection"}:
                save(folder/(ordinal+"_failure.json"),rec)
                raise RuntimeError(str(rec))
            info,arr=trace.finish(rec["detector"],mask)
    check(len(clocks["inference"])==1,"expected exactly one exposure inference")
    check(info["native_segmentation"]["received_raster_hw"]==list(depth.shape),"unexpected cropped detector input")
    nms=info["native_nms"]
    fn=folder/(ordinal+"_candidates.npz")
    np.savez_compressed(fn,**arr)
    maskpath=None
    if mask is not None:
        maskpath=ordinal+"_mask.npy"
        np.save(folder/maskpath,mask,allow_pickle=False)
    stats={"depth_support_load_ms":(end-start)/1e6,"full_detector_call_ms":(toc-tic)/1e6,
           "nms_ms":nms["native_nms_ns"]/1e6,"call_start_monotonic_ns":tic,"call_end_monotonic_ns":toc}
    for key in dict.fromkeys(k for _,_,k in stages):
        intervals=clocks[key]
        stats[key+"_ms"]=sum(b-a for a,b in intervals)/1e6 if intervals else None
        stats[key+"_calls"]=len(intervals)
    stats["internal_warmup_model_forwards"]=sum(a>=x and b<=y for x,y in clocks["internal_warmup"] for a,b in clocks["model_forward"])
    save(folder/(ordinal+"_trace.json"),dict(native_trace=info,native_receiver=rec,clock_domain="host monotonic ns",timing=stats,stage_intervals=clocks))
    return dict(frame_id=row["frame_id"],source_step=row["source_step"],source_time_s=row["source_time_s"],rgb_sha256=row["rgb_sha256"],
        candidate_file=fn.name,mask_file=maskpath,terminal_stage="receiver_depth_rejection" if rec["frozen_accepted"] and not rec["accepted_detector_anchor"] else info["terminal_detector_stage"],
        decoded=nms["decoded_rows"],finite=nms["finite_positive_area_rows"],full_max=nms["max_class_probability"],
        after_conf=nms["after_conf"],after_nms=nms["after_nms"],native_masks=info["native_segmentation"]["after_nonempty_native_masks"],
        legal_anchor=rec["accepted_detector_anchor"],pred_depth=(rec["prediction_depth"] or {}).get("valid_depth_ratio"),timing=stats)

def summaries(rows,fields):
    import numpy as np
    out={}
    for key in fields:
        xs=[r[key] for r in rows if r[key] is not None]
        out[key]=dict(n=len(xs),median=float(np.median(xs)) if xs else None,p95=float(np.percentile(xs,95)) if xs else None,
                      p99=float(np.percentile(xs,99)) if xs else None,maximum=max(xs) if xs else None)
    return out

def predict(root,path,sha):
    batch,rows=formal_inputs(root,path,sha)
    folder=root/"predictions/detector_formal"
    folder.mkdir()  # Exclusive ownership of the first and only six-exposure batch.
    api,parent,cfg,vision=load_api(root)
    original=read(root/"configs/detector_frozen.json")["environment"]
    consumer=vision.InferenceConsumer(cfg,parent)
    for k in ("weight_sha256","wrapper_sha256","parameters","model_task","torch_version","ultralytics_version","opencv_version"):
        check(consumer.detector.provenance[k]==original[k],"frozen identity "+k)
    check(consumer.detector.provenance["class_map"]=={0:"carton"},"class map")
    tracer=api.trace_type()
    warm=one_call(consumer,api,tracer,historical_warmup(parent),folder,"warmup_f411")
    save(folder/"warmup.json",dict(usage="archived f411; excluded from six formal exposures",model_load_ns=consumer.model_load_ns,result=warm))
    records=[]
    for i,row in enumerate(rows):
        result=one_call(consumer,api,tracer,row,folder,f"exposure_{i:02d}")
        check(result["timing"]["internal_warmup_calls"]==0,"unexpected formal warmup")
        records.append(dict(pose=row["pose"],**result))
    save(folder/"stage_output.json",records)
    metrics=[k for k in warm["timing"] if k.endswith("_ms")]
    save(folder/"latency.json",dict(scope="offline same-process observed durations with passive trace overhead, partial nesting; not online delivery",
        load_ms=consumer.model_load_ns/1e6,dependency_import_ms=consumer.detector_dependency_import_ns/1e6,archived_first_call=warm["timing"],
        formal={g:summaries([r["timing"] for r in records if r["pose"]==g],metrics) for g in ("A","B")}))
    files={f.name:digest(f) for f in folder.iterdir() if f.is_file()}
    save(folder/"seal.json",dict(status="SEALED_BEFORE_SUPERVISION",source_group=batch["run_id"],inputs_sha256=sha,
        input_manifest=str(Path(path)),formal_exposures=6,archive_warmup_calls=1,formal_calls=len(records),supervision_read=False,
        all_model_forward_calls=sum(r["timing"]["model_forward_calls"] for r in [warm,*records]),files=files))

def score(root,path,sha):
    import numpy as np
    folder=root/"predictions/detector_formal"
    seal=read(folder/"seal.json")
    check(seal["status"]=="SEALED_BEFORE_SUPERVISION","unsealed")
    for name,expected in seal["files"].items():
        linked(folder,name,expected)
    _,frames=formal_inputs(root,seal["input_manifest"],seal["inputs_sha256"])
    stages=read(folder/"stage_output.json")
    labels=read(linked(root/"supervision",path,sha))
    check(labels["run_id"]==seal["source_group"],"supervision source")
    truth={r["frame_id"]:r for r in labels["frames"]}
    check(set(truth)==set(r["frame_id"] for r in stages) and len(labels["frames"])==6,"supervision identity")
    scores=[]
    for r,f in zip(stages,frames):
        q=truth[r["frame_id"]]
        check(q["source_step"]==r["source_step"] and q["rgb_sha256"]==r["rgb_sha256"]==f["rgb_sha256"],"frame pairing")
        gt=np.load(linked(root/"supervision",q["visible_mask_path"],q["visible_mask_sha256"]),allow_pickle=False).astype(bool)
        z=np.load(f["depth_resolved"],allow_pickle=False)
        support=np.load(f["support_resolved"],allow_pickle=False).astype(bool)
        check(gt.shape==z.shape,"mask dimensions")
        with np.load(folder/r["candidate_file"],allow_pickle=False) as a:
            boxes=a["candidate_xyxy_local_clipped"].astype(float); cs=a["class_probabilities"][:,0]
        yy,xx=np.nonzero(gt);match_count=0;best=None
        if len(xx):
            box=np.array([xx.min(),yy.min(),xx.max()+1,yy.max()+1])
            inter=np.maximum(0,np.minimum(box[2:],boxes[:,2:])-np.maximum(box[:2],boxes[:,:2])).prod(axis=1)
            union=np.maximum(0,boxes[:,2:]-boxes[:,:2]).prod(axis=1)+np.prod(box[2:]-box[:2])-inter
            matches=cs[np.divide(inter,union,out=np.zeros_like(inter),where=union>0)>=.50];match_count=len(matches)
            if match_count:best=float(matches.max())
        tp=fp=fn=None
        if r["mask_file"] is not None:
            mask=np.load(folder/r["mask_file"],allow_pickle=False).astype(bool)
            check(mask.shape==gt.shape,"accepted mask dimensions")
            tp=int((mask & gt).sum());fp=int((mask & ~gt).sum());fn=int((~mask & gt).sum())
        def ratio(n,d):return n/d if d else None
        full=float(q["projection_full_px2"]);inside=float(q["projection_in_frame_px2"])
        check(0<=inside<=full and full>0,"projection")
        depth_valid=int((gt&support&np.isfinite(z)&(z>=.03)&(z<=2.)).sum())
        scores.append(dict(pose=r["pose"],frame_id=r["frame_id"],source_step=r["source_step"],visible_pixels=len(xx),visible_w_px=int(np.ptp(xx)+1) if len(xx) else 0,visible_h_px=int(np.ptp(yy)+1) if len(yy) else 0,depth_valid=depth_valid,
            support_pixels=int((gt&support).sum()),valid_depth_over_visible=ratio(depth_valid,len(xx)),full_projection_fraction=inside/full,
            projection_in_frame_px2=inside,projection_full_px2=full,full_score=r["full_max"],matched_count=match_count,matched_max=best,
            finite=r["finite"],after_conf=r["after_conf"],after_nms=r["after_nms"],native_masks=r["native_masks"],legal_anchor=r["legal_anchor"],pred_domain_depth=r["pred_depth"],
            tp=tp,fp=fp,fn=fn,iou=ratio(tp,tp+fp+fn) if tp is not None else None,precision=ratio(tp,tp+fp) if tp is not None else None,
            recall=ratio(tp,tp+fn) if tp is not None else None))
    table(root/"results/detector_formal_scoring.csv",scores)
    groups={}
    for pose in ("A","B"):
        group=[r for r in scores if r["pose"]==pose]
        count=len(group)
        finite=sum(r["finite"] for r in group)
        conf=sum(r["after_conf"] for r in group)
        keep=sum(r["after_nms"] for r in group)
        groups[pose]=dict(exposures=count,physical_source_groups=1,finite_candidates=finite,confidence_pass_candidates=conf,
            confidence_pass_exposure_rate=sum(r["after_conf"]>0 for r in group)/count,
            confidence_pass_candidate_rate=ratio(conf,finite),nms_kept=keep,nms_retention=ratio(keep,conf),
            native_instance_exposure_rate=sum(r["native_masks"]>0 for r in group)/count,
            legal_anchor_exposure_rate=sum(r["legal_anchor"] for r in group)/count,
            eligible_and_iou_half_exposure_rate=sum(r["legal_anchor"] and r["iou"] is not None and r["iou"]>=.5 for r in group)/count)
        for name in ("iou","precision","recall","pred_domain_depth","full_score","matched_max","full_projection_fraction"):
            vals=[r[name] for r in group if r[name] is not None]
            groups[pose][name]=dict(n=len(vals),median=float(np.median(vals)) if vals else None,
                minimum=min(vals) if vals else None,maximum=max(vals) if vals else None)
    save(root/"results/detector_formal_groups.json",dict(groups=groups,independent_physical_sources=1,
        prediction_seal_sha256=digest(folder/"seal.json"),supervision_manifest_sha256=sha))

if __name__=="__main__":
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("mode",choices=["predict","score"])
    parser.add_argument("--root",required=True,type=Path)
    parser.add_argument("--manifest",required=True,type=Path)
    parser.add_argument("--sha256",required=True,help="preverified input manifest digest")
    a=parser.parse_args()
    (predict if a.mode=="predict" else score)(a.root.resolve(),a.manifest,a.sha256)
