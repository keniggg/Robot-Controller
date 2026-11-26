"""Post-seal scoring only. Restore original exposure states on a separate sensor model; never step dynamics."""
import argparse
import collections
import csv
import hashlib
import importlib.util
import json
import os
import math
from pathlib import Path
import sys

D=Path(__file__).resolve().parents[1]
PAR=D.parent/"SIM-VT-M3-REAPPEAR-01_20261122T055733Z_d27877"

def sha(path):return hashlib.sha256(path.read_bytes()).hexdigest()
def check(ok,msg):
    if not ok:raise RuntimeError(msg)
def read(p):return json.loads(p.read_bytes())
def jl(p):return [json.loads(l) for l in p.read_bytes().splitlines()]
def report(p,x):
    with p.open("x",encoding="utf-8") as f:json.dump(x,f,indent=2,ensure_ascii=False,allow_nan=False);f.write("\n")
def csvout(p,fields,rows):
    with p.open("x",encoding="utf-8-sig",newline="") as f:
        w=csv.DictWriter(f,fieldnames=fields.split(),extrasaction="ignore");w.writeheader();w.writerows(rows)
def local(base,rel,digest=None):
    p=(base/rel).resolve(strict=True);check(base.resolve() in p.parents,"outside recorded directory")
    if digest is not None:check(sha(p)==digest,"file hash "+str(p))
    return p
def module(name,p):
    sp=importlib.util.spec_from_file_location(name,str(p));mod=importlib.util.module_from_spec(sp);sys.modules[name]=mod;sp.loader.exec_module(mod);return mod
def original_inputs(trial):
    iso=read(trial/"isolation_result.json")
    check(iso["sandbox"]["private_namespace_verified"] and not any(iso[k] for k in ("source_changed","import_violations","boundary_attempts")),"invalid or incomplete formal isolation")
    sensor=trial/"vision"
    frames=jl(sensor/"frames.jsonl") if (sensor/"frames.jsonl").exists() else []
    p=trial/"predictions";seal=None;stages=[]
    if (p/"seal.json").exists():
        seal=read(p/"seal.json");check(seal["status"]=="SEALED_BEFORE_SUPERVISION" and not seal["supervision_read"],"prediction seal")
        for name,val in seal["files"].items():local(p,name,val)
        stages=read(p/"stage_output.json")
        check(seal["formal_completed"]==len(stages) and all(x["frame_uid"]==y["frame_uid"] for x,y in zip(stages,frames)),"exposure pairing")
    else:check(not frames,"cannot score an exposure without a sealed predictor")
    return frames,stages,seal

def mask_metrics(np,pred,gt):
    if pred is None:return dict(mask_present=False,mask_pixels=None,mask_iou=None,mask_precision=None,mask_recall=None,tp=None,fp=None,fn=None)
    pred=pred.astype(bool);check(pred.shape==gt.shape,"mask shape")
    a=int((pred & gt).sum());b=int((pred & ~gt).sum());c=int((~pred & gt).sum())
    return dict(mask_present=True,mask_pixels=int(pred.sum()),mask_iou=a/(a+b+c) if a+b+c else None,
                mask_precision=a/(a+b) if a+b else None,mask_recall=a/(a+c) if a+c else None,tp=a,fp=b,fn=c)

def matched(np,a,gt):
    yy,xx=np.nonzero(gt)
    if not len(xx):return 0,None
    bbox=np.array([xx.min(),yy.min(),xx.max()+1,yy.max()+1]);bs=a["candidate_xyxy_local_clipped"].astype(float)
    inter=np.maximum(0,np.minimum(bs[:,2:],bbox[2:])-np.maximum(bs[:,:2],bbox[:2])).prod(axis=1)
    union=np.maximum(0,bs[:,2:]-bs[:,:2]).prod(axis=1)+np.prod(bbox[2:]-bbox[:2])-inter
    selected=a["class_probabilities"][:,0][np.divide(inter,union,out=np.zeros_like(inter),where=union>0)>=.50]
    return len(selected),float(selected.max()) if len(selected) else None

def supervised(trial,out):
    frames,stages,seal=original_inputs(trial)
    check(os.environ.get("INTEGRATED_SANDBOX")=="1" and Path(os.environ["SIMULATION_VALIDATION_OUTPUT"]).resolve()==out.resolve(),"offline label owner")
    check(frames and seal,"no label renders when no exposures")
    code=PAR/"source/worktree/simulation_validation"
    pilot=module("obs03_label_pilot",code/"observation_pilot_vision.py")
    cfg=pilot.prepare_vision_runtime(PAR/"configs/observation_vision.json");pilot.use_local_caches(out)
    import cv2, mujoco as mj, numpy as np
    p3=PAR/"source_snapshot/native/reappear_geometry.py"
    check(sha(p3)=="c04eb7883f5dbdd8aa287a2117a66359f2a2a6097801ce669c3f970e843854ab","projection source")
    geometry_module=module("obs03_score_projector",p3)
    projector_type=geometry_module.Projector
    renderer=pilot.load_frozen("obs03_label_renderer",cfg["dependencies"]["renderer"])
    app=module("obs03_label_appearance",code/"appearance_support.py")
    model=PAR/"models/frozen_scene/model.xml";check(sha(model)==cfg["model_sha256"] and mj.__version__==cfg["mujoco_version"],"supervision model")
    m=mj.MjModel.from_xml_path(str(model));data=mj.MjData(m);cap=renderer.Capture(mj,m,data,cv2)
    projector=projector_type(mj,np,m,model)
    appearance=app.WorktopAppearance(cap,PAR/"configs/appearances/D.json",model,cfg["dependencies"]["renderer"]["path"])
    scores=[];branches=[];sensor=trial/"vision";pred=trial/"predictions";by_id={r["frame_id"]:r for r in stages}
    try:
        for f in frames:
            fid=f["frame_id"];pre=f"f{fid:06d}";r=by_id.get(fid)
            st=np.load(local(sensor,f["capture_state_path"],f["capture_state_sha256"]),allow_pickle=False)
            mj.mj_setState(m,data,st,mj.mjtState.mjSTATE_INTEGRATION)
            mj.mj_kinematics(m,data);mj.mj_comPos(m,data);mj.mj_camlight(m,data)
            state=np.empty_like(st);mj.mj_getState(m,data,state,mj.mjtState.mjSTATE_INTEGRATION)
            check(np.array_equal(st,state) and data.time==f["source_time_s"] and sha(model)==f["capture_model_sha256"],"actual exposure state")
            cam=m.camera(f["camera_id"]).id
            check(np.array_equal(data.cam_xpos[cam],f["camera_pose"]["position_m"]) and np.array_equal(data.cam_xmat[cam].reshape(3,3)@np.diag([1,-1,-1]),f["camera_pose"]["R_world_from_optical"]),"restored wrist pose")
            check(appearance.identity["config_sha256"]==f["appearance"]["config_sha256"],"appearance identity")
            ge=projector.sample(data)
            polygon=clipped=None
            if ge["full_area_px2"] is not None and ge["full_area_px2"]>0:
                g,b,c=projector.geom,projector.body,projector.camera
                box=projector.box@data.geom_xmat[g].reshape(3,3).T+data.geom_xpos[g]
                skin=projector.skin@data.xmat[b].reshape(3,3).T+data.xpos[b]
                optical=(np.concatenate((box,skin))-data.cam_xpos[c])@data.cam_xmat[c].reshape(3,3)*np.array([1,-1,-1])
                fx,fy,cx,cy,w,h=projector.k
                uv=optical[:,:2]/optical[:,2:3]*[fx,fy]+[cx,cy]
                polygon=geometry_module.outline(uv.tolist());clipped=geometry_module.crop(polygon,w,h)
                check(abs(geometry_module.area(polygon)-ge["full_area_px2"])<1e-8 and abs(geometry_module.area(clipped)-ge["in_frame_area_px2"])<1e-8,"projected polygon area identity")
            orig=m.geom_group[cap.display_marker_ids].copy()
            m.geom_group[cap.display_marker_ids]=5
            try:
                appearance.before_render();cap.r.update_scene(data,camera=f["camera_id"],scene_option=cap.actual)
                observed=appearance.record();check(observed["scene_worktop_rgba"]==f["appearance"]["scene_worktop_rgba"],"worktop appearance")
                intr=renderer.camera_intrinsics(cap.r.scene.camera[0],*cfg["resolution_wh"])
                check(intr==f["camera_intrinsics"],"actual wrist frustum")
                gt=cap.target_mask(cap.segmented(cap.r))
                with cap.projection_scene():
                    cap.r.update_scene(data,camera=f["camera_id"],scene_option=cap.solo)
                    projected=cap.target_mask(cap.segmented(cap.r))
            finally:m.geom_group[cap.display_marker_ids]=orig
            z=np.load(local(sensor,f["depth_path"],f["depth_sha256"]),allow_pickle=False)
            support=np.load(local(sensor,f["support_path"],f["support_sha256"]),allow_pickle=False)
            valid=support&np.isfinite(z)&(z>=.03)&(z<=2.)
            assets={}
            for key,a in [("visible",gt),("projected",projected),("valid_depth",valid)]:
                dest=out/(pre+"_"+key+".npy");np.save(dest,a.astype(bool),allow_pickle=False)
                assets[key+"_mask_path"]=str(dest.relative_to(D));assets[key+"_mask_sha256"]=sha(dest)
            detector_mask=np.load(pred/r["mask_file"],allow_pickle=False) if r and r["mask_file"] else None
            count=score=None
            if r:
                with np.load(pred/r["candidate_file"],allow_pickle=False) as ar:count,score=matched(np,ar,gt)
                for method,res in r["tracker"].items():
                    with np.load(local(pred,res["mask_file"],res["mask_file_sha256"]),allow_pickle=False) as ar:
                        gain=(ar["M3"].astype(bool)&~ar["M0"].astype(bool)) if "M0" in ar.files and "M3" in ar.files else None
                        lost=(ar["M0"].astype(bool)&~ar["M3"].astype(bool)) if gain is not None else None
                        for arm in ("M0","M3"):
                            val=ar[arm] if arm in ar.files else None
                            branches.append(dict(frame_id=fid,pose=f["pose"],method=method,branch=arm,m3_added_target_pixels=int((gain & gt).sum()) if arm=="M3" and gain is not None else None,m3_added_nontarget_pixels=int((gain & ~gt).sum()) if arm=="M3" and gain is not None else None,m3_removed_pixels=int(lost.sum()) if arm=="M3" and lost is not None else None,**mask_metrics(np,val,gt)))
            n=int(gt.sum());ns=int((gt&support).sum());nv=int((gt&valid).sum())
            scores.append(dict(frame_id=fid,pose=f["pose"],source_step=f["source_step"],fov_ratio=ge["fov_ratio"],full_projection_area_px2=ge["full_area_px2"],
                in_frame_area_px2=ge["in_frame_area_px2"],full_projection_bbox_xyxy=ge["projected_box_uvuv"],full_polygon_uv=json.dumps(polygon) if polygon is not None else None,clipped_polygon_uv=json.dumps(clipped) if clipped is not None else None,visible_pixels=n,solo_projected_pixels=int(projected.sum()),
                target_depth_ratio=nv/n if n else None,target_support_pixels=ns,target_valid_depth_pixels=nv,raster_valid_depth_pixels=int(valid.sum()),matched_count=count,matched_max=score,
                **assets,**mask_metrics(np,detector_mask,gt)))
    finally:cap.close()
    report(out/"readback.json",dict(source_group=seal["source_group"],prediction_seal_sha256=sha(pred/"seal.json"),
        scored_frames=scores,branch_scores=branches,label_segmentation_renders=2*len(frames),new_rgbd_exposures=0,new_model_forwards=0,new_integrations=0,
        scope="only actual-state offline supervision; native actual visible and isolated in-frame raster; full convex box-plus-skin hull projected analytically"))

EXPOSURE="frame_id frame_uid pose source_step source_time_s rgb_path depth_path capture_state_path support_path capture_started_ns capture_complete_ns persisted_ns rgb_sha256 depth_sha256 valid_depth_mask_path"
DETECT="frame_id pose source_step decoded finite full_max after_conf after_nms native_masks legal_anchor terminal_stage pred_depth model_forward_ms full_detector_call_ms estimator_complete_ns capture_to_consume_ms profile_elapsed_complete_ms call_start_ns call_end_ns published_ns received_ns used_ns"
QUALITY="frame_id pose method branch mask_present mask_pixels q1_state q2_state available mask_path mask_key last_anchor_frame_id last_anchor_source_step last_anchor_delivery_step anchor_age_steps anchor_age_sim_s"
SCORE="frame_id pose source_step fov_ratio full_projection_area_px2 in_frame_area_px2 full_projection_bbox_xyxy full_polygon_uv clipped_polygon_uv visible_pixels solo_projected_pixels target_depth_ratio target_support_pixels target_valid_depth_pixels raster_valid_depth_pixels matched_count matched_max mask_present mask_pixels mask_iou mask_precision mask_recall tp fp fn visible_mask_path visible_mask_sha256 projected_mask_path projected_mask_sha256 valid_depth_mask_path valid_depth_mask_sha256"
BRANCH="frame_id pose method branch m3_added_target_pixels m3_added_nontarget_pixels m3_removed_pixels mask_present mask_pixels mask_iou mask_precision mask_recall tp fp fn"

def export(root,trial):
    check(root.resolve()==D,"incorrect export root")
    frames,stages,seal=original_inputs(trial)
    labels=read(root/"supervision/actual_state_labels/readback.json") if frames else {"scored_frames":[],"branch_scores":[],"label_segmentation_renders":0}
    if frames:check(labels["prediction_seal_sha256"]==sha(trial/"predictions/seal.json") and len(labels["scored_frames"])==len(frames),"scoring identity")
    quality=[];det=[];ex=[];rel=trial.relative_to(root);pred=trial/"predictions"
    for f,score in zip(frames,labels["scored_frames"]):
        out=dict(f,persisted_ns=f["rgbd_persisted_ns"],valid_depth_mask_path=score["valid_depth_mask_path"])
        for k in ("rgb_path","depth_path","support_path","capture_state_path"):out[k]=str(rel/"vision"/f[k])
        ex.append(out)
    for r in stages:
        t=r["timing"]
        det.append(dict(r,model_forward_ms=t["model_forward_ms"],full_detector_call_ms=t["full_detector_call_ms"],capture_to_consume_ms=(r["estimator_complete_ns"]-r["raw_capture_started_ns"])/1e6,
            profile_elapsed_complete_ms=(r["estimator_complete_ns"]-r["raw_capture_started_ns"])/1e6,call_start_ns=t["call_start_monotonic_ns"],
            call_end_ns=t["call_end_monotonic_ns"],published_ns=r["detector_published_ns"],received_ns=r["estimator_received_ns"],used_ns=r["estimator_used_ns"]))
        import zipfile
        for method,q in r["tracker"].items():
            file=local(pred,q["mask_file"],q["mask_file_sha256"])
            with zipfile.ZipFile(file) as z:names=z.namelist()
            for key in ("M0","M3"):
                present=key+".npy" in names
                vd=q["verdict"]["m0_shadow"] if key=="M0" else q["verdict"]
                anchor=q["verdict"]["m3_anchor"]
                quality.append(dict(last_anchor_frame_id=anchor["frame_id"] if anchor else None,last_anchor_source_step=anchor["source_step"] if anchor else None,last_anchor_delivery_step=anchor["delivery_step"] if anchor else None,anchor_age_steps=r["source_step"]-anchor["source_step"] if anchor else None,anchor_age_sim_s=r["source_time_s"]-anchor["source_time_s"] if anchor else None,frame_id=r["frame_id"],pose=r["pose"],method=method,branch=key,
                     mask_present=present,mask_pixels=q[key+"_pixels"] if present else None,q1_state=vd["q1_state"],q2_state=vd["q2_state"],
                     available=vd["available_for_use"],mask_path=str(file.relative_to(root)) if present else None,mask_key=key if present else None))
    csvout(root/"results/formal_exposures.csv",EXPOSURE,ex)
    csvout(root/"results/formal_detection.csv",DETECT,det)
    csvout(root/"results/formal_quality.csv",QUALITY,quality)
    csvout(root/"supervision/frame_scores.csv",SCORE,labels["scored_frames"])
    csvout(root/"supervision/branch_scores.csv",BRANCH,labels["branch_scores"])
    timing=[]
    def percentile(numbers,p):
        if not numbers:return None
        ordered=sorted(numbers);ix=(len(ordered)-1)*p;lo=math.floor(ix);hi=math.ceil(ix)
        return ordered[lo]*(hi-ix)+ordered[hi]*(ix-lo) if lo!=hi else ordered[lo]
    for tag in ["A","B","all"]:
        part=[r for r in stages if tag=="all" or r["pose"]==tag]
        for name in ["decode_ms","preprocess_ms","model_forward_ms","nms_ms","prototype_mask_ms","wrapper_mask_restore_ms","prediction_depth_ms","full_detector_call_ms","capture_to_estimator_complete_ms"]:
            source=[(r["estimator_complete_ns"]-r["raw_capture_started_ns"])/1e6 if name=="capture_to_estimator_complete_ms" else r["timing"].get(name) for r in part]
            x=[v for v in source if v is not None]
            timing.append(dict(pose=tag,stage=name,n=len(x),median_ms=percentile(x,.5),p95_ms=percentile(x,.95),p99_ms=percentile(x,.99),max_ms=max(x) if x else None))
    csvout(root/"results/formal_latency.csv","pose stage n median_ms p95_ms p99_ms max_ms",timing)
    groups=[]
    for tag in ("A","B"):
        x=[r for r in stages if r["pose"]==tag];f=[r for r in ex if r["pose"]==tag];q=[r for r in labels["scored_frames"] if r["pose"]==tag]
        n=len(f)
        targets=[r["matched_max"] for r in q if r["matched_max"] is not None]
        accepted=[r["mask_iou"] for r in q if r["mask_iou"] is not None]
        anchors=sum(r["legal_anchor"] for r in x)
        groups.append(dict(pose=tag,actual_exposures=n,completed=len(x),decoded=sum(r["decoded"] for r in x),
            confidence_pass_candidates=sum(r["after_conf"] for r in x),confidence_pass_frames=sum(r["after_conf"]>0 for r in x),
            after_nms=sum(r["after_nms"] for r in x),instance_mask_frames=sum(r["native_masks"]>0 for r in x),legal_anchor_frames=anchors,
            legal_anchor_rate=anchors/n if n else None,matched_score_median=percentile(targets,.5),mask_iou_median=percentile(accepted,.5),
            supervised_frames=len(q),distinct_source_groups=1 if n else 0))
    csvout(root/"results/formal_visual_group_metrics.csv","pose actual_exposures completed decoded confidence_pass_candidates confidence_pass_frames after_nms instance_mask_frames legal_anchor_frames legal_anchor_rate matched_score_median mask_iou_median supervised_frames distinct_source_groups",groups)
    report(root/"audit/formal_visual_counts.json",dict(exposures=len(ex),formal_detection_records=len(det),formal_forward_calls=seal["formal_model_forwards"] if seal else 0,
        warmup_forward_calls=seal["warmup_model_forwards"] if seal else 0,warmup_calls=seal["warmup_calls"] if seal else 0,
        A=sum(f["pose"]=="A" for f in ex),B=sum(f["pose"]=="B" for f in ex),legal_anchors=sum(r["legal_anchor"] for r in stages),
        label_segmentation_renders=labels["label_segmentation_renders"],raw_acquisition_renders=2*len(ex),use_scope="recorded model and estimator in same worker; observation-only"))
if __name__=="__main__":
    ap=argparse.ArgumentParser(description=__doc__)
    ap.add_argument("mode",choices=["labels","export"]);ap.add_argument("trial",type=Path)
    args=ap.parse_args();trial=args.trial.resolve()
    if args.mode=="labels":supervised(trial,Path(os.environ["SIMULATION_VALIDATION_OUTPUT"]).resolve())
    else:export(D,trial)
