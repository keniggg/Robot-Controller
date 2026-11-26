"""Build observation-only regular slots and independent labels from sealed E02-B sources."""
import argparse
from collections import Counter
from copy import deepcopy
import importlib.util
import math
from pathlib import Path

import numpy as np
from PIL import Image

from study_b import D, R, E02A, check_root, load, require, rows, save, sha, write_rows

A_CONFIG = E02A/"configs/abstract_tactile_v1.json"
A_CODE = E02A/"scripts/build_observations.py"
spec = importlib.util.spec_from_file_location("abstract_tactile_a", A_CODE)
a = importlib.util.module_from_spec(spec)
spec.loader.exec_module(a)

RESP = ("virtual_tactile_left","virtual_tactile_right")
TYPES = ("nominal","delay30","drop_burst","assumed_rgbd_delay","assumed_local_depth_missing")
CONTACT = {"none":"no_contact","left_only":"left_only_contact","right_only":"right_only_contact",
           "bilateral":"bilateral_contact"}
FILES = dict(rgb=("raw_rgb",".png"), depth=("raw_depth",".npy"), support=("depth_support",".npy"),
             yolo_mask=("yolo_predictions",".npy"))


def norm_step(frame):
    steps = [frame[k] for k in ("step","physics_step") if k in frame]
    require(len(set(steps))==1 and type(steps[0]) is int, "Missing or conflicting physical step")
    return steps[0]


def only(x,keys):
    require(isinstance(x,dict) and set(x)==set(keys), "Unexpected observed fields: "+str(list(x) if isinstance(x,dict) else type(x)))
    return x


def scalar(x):
    return type(x) in (int,float) and math.isfinite(x)


def vector(x,n):
    return isinstance(x,list) and len(x)==n and all(scalar(v) for v in x)


def clean_asset(root,trial,key,ref):
    require(type(ref) is str,"Missing required asset path "+key)
    rel=Path(ref)
    require(not rel.is_absolute() and ".." not in rel.parts,"Unsafe asset path")
    folder,ext=FILES[key]
    base=root/D/folder/trial
    if key=="depth" and rel.parts[:2]==D.parts and "assumed_visual_quality" in rel.parts:
        base=root/D/"assumed_visual_quality"/trial/"synthetic_local_depth_missing"
    p=(root/rel).resolve(strict=True)
    require(p==root/rel and base in p.parents and p.suffix==ext and p.is_file(), "Non-observation asset path: "+ref)
    return p


def robot(frame):
    return a.public_robot(dict(robot_state=dict(robot_joint_state=frame["robot_joint_state"],
               robot_ee_pose=frame["robot_ee_pose"],gripper_opening=frame["gripper_opening_m"],
               gripper_command=frame["gripper_command"])))


def truth_and_labels(dense, summary):
    dt=summary["dt_s"]
    events={e["physics_step"]:[] for e in summary["events"]}
    for e in summary["events"]:
        name=e["event"]
        if name in ("contact_loss","contact_recovery"):
            events[e["physics_step"]].append(name)
    seq=[]
    event_id=None
    previous=None
    for i,row in enumerate(dense):
        step=norm_step(row)
        stamp=row["timestamp_sim"]
        require(step==i and abs(stamp-step*dt)<5e-9,"Dense physical clock mismatch")
        lhs,rhs=(row[side+"_contact_gt"] for side in ("left","right"))
        on_force=[row[side+"_contact_force_gt"] for side in ("left","right")]
        require(all(scalar(v) and v>=0 for v in on_force) and
                [lhs,rhs]==[v>1e-6 for v in on_force],"Inconsistent normal-force-qualified side")
        raw={(False,False):"none",(True,False):"left_only",(False,True):"right_only",(True,True):"bilateral"}
        require(row["contact_state_gt"]==raw[(lhs,rhs)],"Conflicting original contact flags")
        contact=CONTACT[row["contact_state_gt"]]
        if row.get("bilateral_hold_component_gt",False):
            require(lhs and rhs and row["control_segment"]=="hold","Invalid hold component in physical source")
            state="bilateral_hold_component"
        else:
            state=contact
        if state!=previous:
            event_id=f"{row['trial_id']}/{state}/{step}"
        previous=state
        seq.append(dict(run_id=row["run_id"],trial_id=row["trial_id"],physics_step=step,
                        timestamp_sim=stamp,state_label=state,state_valid=True,label_source="mujoco_positive_contact_force",
                        contact_state=contact,interaction_events=events.get(step,[]),event_id=event_id,
                        slip_label="unknown",slip_validity=False))
    return seq


def no_image():
    return dict(rgb=None,depth=None,support=None,yolo_mask=None,camera_intrinsics=None,
                rgbd_available=False,image_age_s=None,yolo_status="image_unavailable",
                predicted_bbox=None,confidence=None,target_available=False,track_status="unavailable",
                tracking_age_s=None,tracking_confidence=None,depth_valid_ratio=None,surface_centroid_m=None)


def observed_visual(raw,pred,track,age=0.0,depth_ref=None,depth_override=None):
    require(pred["detection_status"]==track["detection_status"],"Prediction/track status mismatch")
    has_mask=pred["detection_status"]=="detected" and pred["predicted_mask"] is not None
    tracked=track["tracking_status"] in ("observed","coasting")
    tracking_age=track["observation_age"]
    quality=depth_override if depth_override is not None else (pred["depth_quality"] or {})
    result=dict(
        rgb=raw["rgb_path"],depth=depth_ref or raw["depth_path"],support=raw["depth_support_mask"],
        yolo_mask=pred["predicted_mask"] if has_mask else None,
        camera_intrinsics={k:raw["camera_intrinsics"][k] for k in a.CAMERA_FIELDS},
        rgbd_available=True,image_age_s=age,yolo_status=pred["detection_status"],
        predicted_bbox=pred["predicted_bbox"] if has_mask else None,confidence=pred["confidence"] if has_mask else None,
        target_available=has_mask,track_status=track["tracking_status"],
        tracking_age_s=(tracking_age+age if tracked and tracking_age is not None else None),
        tracking_confidence=track["tracking_confidence"] if tracked else None,
        depth_valid_ratio=quality.get("valid_depth_ratio") if has_mask else None,
        surface_centroid_m=quality.get("visible_surface_centroid_camera_optical_m") if has_mask else None,
    )
    require(has_mask==(result["yolo_mask"] is not None),"Missing predicted mask")
    return result


def depth_summary(depth,support,mask,intrinsics):
    if mask is None:
        return {}
    candidate=mask & support
    use=candidate & np.isfinite(depth) & (depth>=.03) & (depth<=2.)
    y,x=np.where(use)
    z=depth[use].astype(float)
    k=intrinsics
    points=np.column_stack(((x-k["cx"])*z/k["fx"], (y-k["cy"])*z/k["fy"], z))
    return {"valid_depth_ratio":float(use.sum()/candidate.sum()) if candidate.any() else None,
            "visible_surface_centroid_camera_optical_m":points.mean(axis=0).tolist() if len(z) else None}


def prepare_frames(root, trial, dense, frames, predictions, tracks, condition, derivatives):
    rcon={f["frame_id"]:f for f in frames}
    pred={f["frame_id"]:f for f in predictions}
    track={f["frame_id"]:f for f in tracks}
    require(len(rcon)==len(frames)==len(pred)==len(track) and set(rcon)==set(pred)==set(track),"Missing visual or inference rows")
    dt=0.002
    regular=[f for f in frames if f["regular_sample"]]
    index={f["frame_id"]:f for f in regular}
    expected_steps=[math.ceil(i/(15*dt)-1e-9) for i in range(len(regular))]
    require([norm_step(f) for f in regular]==expected_steps,"Original regular 15 Hz grid mismatch")
    delay,loc=derivatives
    chosen=(regular if condition in ("assumed_rgbd_delay","assumed_local_depth_missing") else frames)
    out=[]
    per_frame={}
    last=-1
    for frame in chosen:
        step=norm_step(frame)
        fid=frame["frame_id"]
        simulation_time=frame["timestamp_sim"]
        require(last<step<len(dense) and dense[step]["timestamp_sim"]==simulation_time and
                pred[fid]["timestamp_sim"]==simulation_time and track[fid]["timestamp_sim"]==simulation_time,
                "Original RGB-D or inference clock mismatch")
        last=step
        if condition=="assumed_rgbd_delay":
            dr=delay[fid]
            require(dr["consumer_step"]==step and dr["consumer_timestamp_sim"]==simulation_time,"Visual delay consumer mismatch")
            if not dr["rgbd_available"]:
                v=no_image()
                source_step=delivery_step=None
            else:
                source_frame=index[dr["source_frame_id"]]
                source_step=norm_step(source_frame)
                delivery_step=dr["delivery_step"]
                require(source_step==dr["source_step"] and delivery_step==source_step+30 and
                        source_step<=delivery_step<=step and step-source_step<=100,
                        "Non-causal assumed RGB-D delay")
                source_key=source_frame["frame_id"]
                v=observed_visual(source_frame,pred[source_key],track[source_key],(step-source_step)*dt)
        elif condition=="assumed_local_depth_missing":
            replacement=loc[fid]
            require(replacement["frame_id"]==fid and replacement["timestamp_sim"]==simulation_time,
                    "Fault depth provenance mismatch")
            mask=pred[fid]["predicted_mask"]
            mask=np.load(clean_asset(root,trial,"yolo_mask",mask),allow_pickle=False) if mask else None
            support=np.load(clean_asset(root,trial,"support",frame["depth_support_mask"]),allow_pickle=False)
            depth=np.load(clean_asset(root,trial,"depth",replacement["fault_depth"]),allow_pickle=False)
            q=depth_summary(depth,support,mask,frame["camera_intrinsics"])
            v=observed_visual(frame,pred[fid],track[fid],0.,replacement["fault_depth"],q)
            source_step=delivery_step=step
        else:
            v=observed_visual(frame,pred[fid],track[fid])
            source_step=delivery_step=step
        out.append(dict(run_id=dense[step]["run_id"],trial_id=trial,frame_id=fid,physics_step=step,
                        timestamp_sim=simulation_time,regular_sample=frame["regular_sample"],
                        robot_state=robot(frame),visual_observation=v))
        per_frame[fid]=dict(visual_source_step=source_step,visual_delivery_step=delivery_step)
    return out,per_frame


def checked_slot(row,root,trial,slot,materialize=False):
    only(row,("slot","robot_state","sensor_observation"))
    require(type(row["slot"]) is int and row["slot"]==slot,"Slot must be contiguous")
    robot0=only(row["robot_state"],("robot_joint_state","robot_ee_pose","gripper_opening","gripper_command"))
    require(all(scalar(v) for v in only(robot0["robot_joint_state"],a.JOINTS).values()) and
            scalar(robot0["gripper_opening"]) and vector(robot0["gripper_command"],2),"Robot state mismatch")
    ee=only(robot0["robot_ee_pose"],("position_m","quaternion_wxyz","frame"))
    require(vector(ee["position_m"],3) and vector(ee["quaternion_wxyz"],4) and ee["frame"]=="Link6","EE fields mismatch")
    obs=only(row["sensor_observation"],("visual_observation","tactile_observation"))
    v=only(obs["visual_observation"],no_image())
    for boolean in ("rgbd_available","target_available"):
        require(type(v[boolean]) is bool,"Invalid visual validity flag")
    if v["rgbd_available"]:
        require(all(v[k] is not None for k in ("rgb","depth","support")) and scalar(v["image_age_s"]) and
                v["image_age_s"]>=0 and v["yolo_status"] in a.DETECTIONS and v["track_status"] in a.TRACKS,
                "Invalid RGB-D observation")
        camera=only(v["camera_intrinsics"],a.CAMERA_FIELDS)
        require(all(scalar(camera[key]) for key in a.CAMERA_FIELDS[:-1]) and camera["depth_unit"]=="m","Camera fields mismatch")
    else:
        require(v==no_image(),"Missing image carries data")
    require(v["target_available"]==(v["yolo_status"]=="detected") and v["target_available"]==(v["yolo_mask"] is not None),
            "Target prediction flags disagree")
    require(v["predicted_bbox"] is None or vector(v["predicted_bbox"],4),"Invalid observation box")
    require(v["surface_centroid_m"] is None or vector(v["surface_centroid_m"],3),"Invalid depth centroid")
    for k in ("confidence","tracking_confidence","tracking_age_s","depth_valid_ratio"):
        require(v[k] is None or scalar(v[k]) and v[k]>=0,"Invalid visual scalar "+k)
    paths={k:clean_asset(root,trial,k,v[k]) for k in FILES if v[k] is not None}
    t=only(obs["tactile_observation"],(*RESP,"valid_mask","quality"))
    q=only(t["quality"],a.QUALITY_FIELDS)
    available=q["observation_available"]
    require(type(available) is bool and q["sensor_valid"] is available and q["missing"] is (not available) and
            type(q["new_sample"]) is bool and not(q["new_sample"] and not available) and
            q["mapping_valid"] is True and q["calibration_valid"] is False and
            q["physical_channel_mapping_valid"] is False,"Contradictory tactile quality")
    age=q["sample_age"]
    require(age is None or scalar(age) and age>=0,"Invalid tactile age")
    require(t["valid_mask"]==[available,available] and
            all(scalar(t[k]) and 0<=t[k]<1 if available else t[k] is None for k in RESP),"Invalid tactile response")
    require((available and q["missing_reason"] is None and q["saturation"] is False and age is not None and age<=.04)
            or (not available and q["missing_reason"] in ("stale","no_prior_delivery") and q["saturation"] is None),
            "Incorrect expiry or saturation")
    public={k:x for k,x in v.items() if k not in FILES}
    if materialize:
        for key in FILES:
            path=paths.get(key)
            if key=="rgb" and path:
                with Image.open(path) as image:
                    public[key]=np.asarray(image.convert("RGB"))
            else:
                public[key]=np.load(path,allow_pickle=False) if path else None
    return dict(robot_state=robot0,sensor_observation=dict(visual_observation=public,tactile_observation=t))


def load_model(path,root,materialize=False):
    rel=path.resolve(strict=True).relative_to(root.resolve(strict=True))
    require(len(rel.parts)==6 and rel.parts[:3]==(*D.parts,"sensor_observation") and rel.parts[3] in TYPES and
            rel.name=="camera_model_input.jsonl","Loader accepts only regular observation files")
    for slot,row in enumerate(rows(path)):
        yield checked_slot(row,root,rel.parts[4],slot,materialize)


def test_boundary(path,root,trial):
    first=rows(path)[0]
    cases=(
        ((),"simulation_ground_truth",{}),((),"research_labels",{}),((),"trial_id","trial"),
        (("robot_state",),"simulation_phase","S4"),(("robot_state",),"object_pose_gt",[0,0,0]),
        (("robot_state",),"ctrl",[0]*8),(("sensor_observation",),"state_label","no_contact"),
        (("sensor_observation","tactile_observation"),"right_contact_force_gt",2.0),
        (("sensor_observation","tactile_observation","quality"),"slip_label","negative"),
        (("sensor_observation","visual_observation"),"visibility_ratio_gt",1.0),
        (("sensor_observation","visual_observation"),"depth","datasets/SIM_E02_B/research_labels/"+trial+".jsonl"),
        (("sensor_observation","visual_observation"),"rgb","../../"+trial+".png"),
    )
    result=[]
    for branch,key,value in cases:
        candidate=deepcopy(first)
        node=candidate
        for field in branch:
            node=node[field]
        node[key]=value
        try:
            checked_slot(candidate,root,trial,0)
        except (ValueError,OSError):
            result.append(key)
        else:
            raise ValueError("Loader leakage test accepted "+key)
    for bad in (root/D/"research_labels"/(trial+".jsonl"),root/D/"physics_truth"/trial/"steps.jsonl",
                path.parent/"camera_aligned.jsonl"):
        try:
            next(load_model(bad,root))
        except ValueError:
            result.append(bad.name)
        else:
            raise ValueError("Loader loaded a non-model partition")
    sample=next(load_model(path,root,True))["sensor_observation"]["visual_observation"]
    require(sample["rgb"].shape==(489,653,3) and sample["depth"].shape==(489,653) and
            sample["support"].shape==(489,653),"Decoded observation dimensions differ")
    return result


def independent_align_check(aligned,delivered,cfg,provenance):
    ptr=0
    matches=0
    for f in aligned:
        now=f["physics_step"]
        while ptr<len(delivered) and delivered[ptr]["delivery_step"]<=now:
            ptr+=1
        previous=delivered[ptr-1] if ptr else None
        source=previous["physics_step"] if previous else None
        delay=previous["delivery_step"] if previous else None
        age=round((now-source)*cfg["physics_dt_s"],12) if previous else None
        valid=age is not None and age<=cfg["max_sample_age_s"]
        tact=f["sensor_observation"]["tactile_observation"]
        require(tact["source_step"]==source and tact["delivery_step"]==delay and tact["quality"]["sample_age"]==age and
                tact["quality"]["observation_available"]==valid and
                all(tact[k]==(previous["tactile_observation"][k] if valid else None) for k in RESP),
                "Independent as-of verification failed")
        record=provenance[f["frame_id"]]
        v0,vd=record["visual_source_step"],record["visual_delivery_step"]
        require(v0 is None or v0<=vd<=now,"Future visual frame in model timeline")
        matches+=1
    return matches


def coverage_for_trial(labels, delivered, reg, evaluation, dt):
    states={}
    hold=[r["state_label"] for r in labels]
    contact=[r["contact_state"] for r in labels]
    valid_trial_status=[e["target_prediction_agrees"] for e in evaluation if e["regular_sample"]]
    require(len(valid_trial_status)==len(reg),"Missing regular target evaluation")
    for label in (*CONTACT.values(),"bilateral_hold_component","unknown"):
        axis=hold if label=="bilateral_hold_component" else contact
        flags=[axis[r["physics_step"]]==label for r in reg]
        tactile=[r["sensor_observation"]["tactile_observation"] for r in reg]
        visual=[r["sensor_observation"]["visual_observation"] for r in reg]
        windows={}
        for n in (3,5,8,15):
            starts=[i for i in range(len(reg)-n+1) if all(flags[i:i+n]) and all(t["quality"]["sensor_valid"] for t in tactile[i:i+n])
                    and all(v["rgbd_available"] for v in visual[i:i+n])]
            windows[str(n)]={"valid_rgbd_tactile":len(starts),"with_at_least_one_matched_fresh_target_prediction":
                            sum(any(valid_trial_status[i:i+n]) for i in starts)}
        states[label]={"dense_samples":axis.count(label),"physical_span_sum_s":axis.count(label)*dt,
                       "tactile_100hz_samples":sum(axis[r["physics_step"]]==label for r in delivered),
                       "camera_regular_15hz_samples":sum(flags),
                       "usable_fresh_target_predictions":sum(f and m for f,m in zip(flags,valid_trial_status)),
                       "nonzero_tactile_with_target_predictions":sum(f and m and any((t[k] or 0)>0 for k in RESP)
                                                for f,m,t in zip(flags,valid_trial_status,tactile)),
                       "homogeneous_windows_diagnostic_only":windows}
    return states


def sample_formula_check(dense,delivered,parameter):
    x=parameter["reference_force_N"]
    for d in delivered:
        src=norm_step(d)
        dst=d["delivery_step"]
        require(dst==src+parameter["delay_steps"] and d["delivery_timestamp_sim"]==dense[dst]["timestamp_sim"],
                "Tactile delivery does not match physical clock")
        expected=[]
        for side in ("left","right"):
            f=dense[src][side+"_contact_force_gt"]
            expected.append(f/(f+x))
        require([d["tactile_observation"][k] for k in RESP]==expected,
                "Same-side tactile response diverges from frozen formula")


def publish(root,trials):
    check_root(root)
    cfg=load(A_CONFIG)
    t_cond={k:cfg["conditions"][k] for k in TYPES[:3]}
    base=root/D
    label_dir=base/"research_labels"
    gt_dir=base/"simulation_ground_truth"
    label_dir.mkdir()
    gt_dir.mkdir()
    stats={}
    immutable=[]
    model_paths=[]
    coverage={}
    for trial in trials:
        physical=base/"physics_truth"/trial
        summary=load(physical/"summary.json")
        require(summary["status"]=="complete_guarded_physics" and not summary["pilot"],"Only complete frozen non-pilot physics")
        dense_path=physical/"steps.jsonl"
        dense=rows(dense_path)
        labels=truth_and_labels(dense,summary)
        lp=label_dir/(trial+".jsonl")
        write_rows(lp,labels)
        vp=base/"annotations"/trial/"frames.jsonl"
        pp=base/"yolo_predictions"/trial/"predictions.jsonl"
        tp=base/"tracking"/trial/"observations.jsonl"
        frames,preds,tracks=map(rows,(vp,pp,tp))
        receipts={str(p.relative_to(root)):sha(p) for p in (dense_path,physical/"summary.json",vp,pp,tp,lp)}
        gp=gt_dir/(trial+".json")
        save(gp,dict(trial=trial,scope="evaluation only",dense_physics_path=str(dense_path.relative_to(root)),
                     dense_sha256=sha(dense_path),joint_state_and_contact_scope="true solver records",
                     visual_truth_index=str(vp.relative_to(root)),source_group=summary["physical_condition_id"]))
        vd=base/"assumed_visual_quality"/trial
        dd=vd/"assumed_rgbd_delay.jsonl"
        ll=vd/"assumed_local_depth_manifest.json"
        require(dd.is_file()==ll.is_file(),"Partially written visual derivative")
        if dd.is_file():
            d={r["consumer_frame_id"]:r for r in rows(dd)}
            l={r["frame_id"]:r for r in load(ll)["rows"]}
            kinds=TYPES
            receipts.update({str(p.relative_to(root)):sha(p) for p in (dd,ll)})
        else:
            d,l={},{}
            kinds=TYPES[:3]
        immutable.append(receipts)
        per_branch={}
        for name in kinds:
            tf=t_cond.get(name,t_cond["nominal"])
            attempts, delivers=a.sample(dense,cfg,tf)
            sample_formula_check(dense,delivers,tf)
            prepared,prov=prepare_frames(root,trial,dense,frames,preds,tracks,name,(d,l))
            fixed=[r for r in prepared if r["regular_sample"]]
            aligned=a.align(prepared,delivers,cfg)
            reg=a.align(fixed,delivers,cfg)
            count=independent_align_check(aligned,delivers,cfg,prov)+independent_align_check(reg,delivers,cfg,prov)
            if name=="nominal":
                source_eval=root/R/"vision"/(trial+"_frames.jsonl")
                receipts[str(source_eval.relative_to(root))]=sha(source_eval)
                coverage[trial]=coverage_for_trial(labels,delivers,reg,rows(source_eval),summary["dt_s"])
            features=[a.model_record(row,slot) for slot,row in enumerate(reg)]
            mapping=[dict(slot=slot,**a.standard_frame(r),**prov[r["frame_id"]]) for slot,r in enumerate(reg)]
            audit=[dict(**r,**prov[r["frame_id"]]) for r in aligned]
            dest=base/"sensor_observation"/name/trial
            dest.mkdir(parents=True)
            for fn,data in (("tactile_attempts.jsonl",attempts),("tactile_samples.jsonl",delivers),
                            ("camera_aligned.jsonl",audit),("camera_model_input.jsonl",features),
                            ("regular_slot_index.jsonl",mapping)):
                write_rows(dest/fn,data)
            entry=dest/"camera_model_input.jsonl"
            require(sum(1 for _ in load_model(entry,root))==len(reg),"Loader skipped aligned rows")
            model_paths.append((trial,entry))
            q=[r["sensor_observation"]["tactile_observation"]["quality"] for r in reg]
            fv=[r["sensor_observation"]["visual_observation"] for r in reg]
            per_branch[name]=dict(attempts=len(attempts),deliveries=len(delivers),audit_rows=len(audit),regular_rows=len(reg),
                                  independent_alignment_checks=count,
                                  missing_tactile=sum(f["missing"] for f in q),
                                  missing_rgbd=sum(not f["rgbd_available"] for f in fv),
                                  target_masks=sum(f["target_available"] for f in fv),
                                  depth_source_kind=("assumed_fixed_rectangle_nan" if name=="assumed_local_depth_missing" else "ideal_axial_depth"),
                                  available_tactile_age_max_s=max((f["sample_age"] for f in q if f["sensor_valid"]),default=None),
                                  audit_hashes={p.name:sha(p) for p in sorted(dest.glob("*.jsonl"))})
        states=Counter(r["state_label"] for r in labels)
        stats[trial]=dict(dense_rows=len(dense),state_counts=dict(states),branches=per_branch,
                          physical_source_group=summary["physical_condition_id"])
    trial,model=model_paths[0]
    leakage=test_boundary(model,root,trial)
    save(root/R/"multimodal_validation.json",dict(status="PASS",trials=stats,rejected_loader_cases=leakage,
         physical_channel_mapping_valid=False,calibration_valid=False,source_type="abstract_simulation",
         channel_count=2,source_config_sha256=sha(A_CONFIG),source_builder_sha256=sha(A_CODE),input_hashes=immutable,
         output_scope="observation-only regular model input; original clocks, tactile and visual delay are causal"))
    save(root/R/"joint_state_observation_coverage.json",dict(
         trials=coverage, windows="[3,5,8,15] homogeneous regular frame sequences; overlap is descriptive only",
         bilateral_hold_is_subset=True, slip_label_unknown=True))
    print("Multimodal checks passed for",len(trials),"trials and",sum(len(x["branches"]) for x in stats.values()),"branches.")
    print("Rejected",len(leakage),"loader boundary tests.")


if __name__=="__main__":
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("--root",required=True,type=Path)
    p.add_argument("--trials",required=True,nargs="+")
    x=p.parse_args()
    publish(x.root.resolve(strict=True),x.trials)
