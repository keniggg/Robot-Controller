"""Pair archived causal decisions with independently generated visible masks and pad truth."""
import argparse
import ast
from collections import defaultdict, Counter
import csv
import hashlib
import json
from pathlib import Path

METHODS=("V1","V2")
DT=.002
QUALIFICATION_IOU=.5
TARGET_EXPOSURES=5
TARGET_SPAN_S=.25


def require(condition, note):
    if not condition:
        raise ValueError(note)


def read(path):
    return json.loads(path.read_bytes())


def stream_rows(path):
    if path.is_file():
        with path.open("rb") as stream:
            for line in stream:
                if line.strip():
                    yield json.loads(line)


def rows(path):
    return list(stream_rows(path))


def physics_rows(path):
    for raw in stream_rows(path):
        compact = {k:raw[k] for k in ("source_step","simulation_time_s","run_id","phase",
                   "runtime_guard_status","source_group_id")}
        compact["all_pairs"] = [p for p in raw.get("all_pairs",()) if p.get("target_finger")]
        compact["strict_pad_contacts"] = [p for p in raw.get("strict_pad_contacts",()) if p.get("target_finger")]
        yield compact


def digest(path):
    with path.open("rb") as stream:
        h=hashlib.sha256()
        for block in iter(lambda:stream.read(1048576),b""):
            h.update(block)
        return h.hexdigest()


def save(path, data):
    with path.open("x",encoding="utf-8") as stream:
        dump=json.dumps(data,ensure_ascii=False,indent=2,allow_nan=False)
        stream.write(dump+"\n")


def table(path, items, fields=None):
    with path.open("x",encoding="utf-8-sig",newline="") as f:
        writer=csv.DictWriter(f,fieldnames=fields or list(items[0]),extrasaction="raise")
        writer.writeheader()
        writer.writerows(items)


def mask(path):
    data=path.read_bytes()
    require(data[:6]==b"\x93NUMPY" and data[6] in (1,2,3),"Expected an NPY mask")
    width=2 if data[6]==1 else 4
    start=8+width+int.from_bytes(data[8:8+width],"little")
    header=ast.literal_eval(data[8+width:start].decode("utf-8" if data[6]==3 else "latin-1"))
    bins=data[start:]
    h,w=header["shape"]
    require(header["descr"] in ("|b1","|u1") and not header["fortran_order"] and len(bins)==h*w,
            "Unsupported boolean mask layout")
    if header["descr"]=="|u1":
        bins=bins.translate(bytes([0]+[1]*255))
    return (h,w),int.from_bytes(bins,"little")


def checked_mask(root, reference):
    file=(root/reference["path"]).resolve(strict=True)
    require(root in file.parents and digest(file)==reference["sha256"], "Mask source hash differs")
    return mask(file)


def iou(prediction, truth):
    if prediction is None or truth is None:
        return None
    (ps,p),(ts,t)=prediction,truth
    require(ps==ts, "Mask coordinates differ")
    if not p:
        return None
    numerator = p & t
    denominator = p | t
    count=lambda n:n.bit_count() if hasattr(n,"bit_count") else bin(n).count("1")
    return count(numerator)/count(denominator)


def active_contacts(row, allowed=True):
    contacts = row.get("strict_pad_contacts" if allowed else "all_pairs", [])
    if allowed and row.get("runtime_guard_status")!="PASS":
        return []
    return [r for r in contacts if r.get("target_finger") is True and
            (not allowed or r.get("pad_region_qualified") is True and r.get("active_force_contact") is True) and
            r["efc_address"]>=0 and r["distance_m"]<=0. and r["normal_force_n"]>0.]


def side(row):
    names={r.get("finger_side") for r in active_contacts(row)}
    require(names<= {"left","right"}, "Unknown allowed finger side")
    return ("bilateral" if len(names)==2 else next(iter(names))+"_only" if names else None)


def times(row):
    return None if row is None else {k:row[k] for k in ("source_step","simulation_time_s")}


def contact_event(row):
    return None if row is None else {**times(row),"phase":row["phase"],
        "contacts":active_contacts(row,False),"active_guarded_sides":side(row)}


def duration(row,nxt):
    if nxt is None or nxt["source_step"]!=row["source_step"]+1:
        return 0.
    d=nxt["simulation_time_s"]-row["simulation_time_s"]
    require(abs(d-DT)<1e-9,"Archive physics step was not 2 ms")
    return d


def split_segments(steps, test, key):
    events=[]
    group=[]
    for obs in steps:
        if test(obs):
            if group and (obs["step"]!=group[-1]["step"]+1 or key(obs)!=key(group[-1])):
                events.append(group)
                group=[]
            group.append(obs)
        elif group:
            events.append(group)
            group=[]
    if group:
        events.append(group)
    return events


def as_segment(trial,method,kind,g):
    counts={r["frame_id"]:r for r in g if r["frame_id"] is not None}
    stamped=[r for r in counts.values() if r["contact_sampled"]]
    exposure_times=[r["frame_time"] for r in counts.values()]
    exposure_contact_times=[r["frame_time"] for r in stamped]
    span=(max(exposure_contact_times)-min(exposure_contact_times) if exposure_contact_times else 0.)
    return dict(trial_id=trial,method=method,kind=kind,start_step=g[0]["step"],
                end_step=g[-1]["step"]+(1 if g[-1]["dt"] else 0), start_sim_time_s=g[0]["sim_s"],
                end_sim_time_s=g[-1]["sim_s"]+g[-1]["dt"],
                duration_s=round(sum(x["dt"] for x in g),12),unique_exposures=len(counts),
                first_last_exposure_span_s=(round(max(exposure_times)-min(exposure_times),12)
                                            if exposure_times else 0.),
                qualified_contact_sampled_exposures=len(stamped),
                first_last_contact_sampled_exposure_span_s=round(span,12),
                longest_consecutive_exposures=longest_consecutive(sorted(r["frame_id"] for r in stamped)),
                tactile_sample_count=len({r["tactile_id"] for r in g if r["tactile_id"] is not None}),
                contact_modes="|".join(sorted({r["mode"] for r in g if r["mode"]})),
                first_frame_id=min(counts,default=None),last_frame_id=max(counts,default=None))


def longest_consecutive(ids):
    result=run=0
    previous=None
    for fid in ids:
        run=run+1 if previous is not None and fid==previous+1 else 1
        result=max(result,run)
        previous=fid
    return result


def quality_class(track,score):
    if score is None:
        return "UNEVALUABLE_NO_CANDIDATE_OR_TRUTH"
    good=score>=QUALIFICATION_IOU
    q1=track["q1_state"]
    return ("GOOD" if good else "BAD")+"_"+("ACCEPT" if q1=="VALID" else "REJECT" if q1=="REJECTED" else "UNCERTAIN")


EXPOSURE_FIELDS="""trial_id,frame_id,frame_uid,source_step,simulation_time_s,phase,method,raw_rgb_path,raw_rgb_sha256,raw_depth_path,raw_depth_sha256,
mask_path,mask_sha256,supervision_visible_mask_path,supervision_visible_mask_sha256,truth_evaluable,mask_iou,detector_mask_iou,detector_status,
detector_scheduled,q1_state,q1_reason,offline_q1_class,evidence_kind,anchor_frame_id,active_contact_at_exposure,left_support,right_support,
online_candidate_at_capture,offline_qualified_at_capture,online_candidate_any_associated_decision,verified_any_associated_decision,
first_online_associated_step,last_online_associated_step,first_verified_associated_step,last_verified_associated_step,sensed_tactile_at_capture_id,
sensed_tactile_at_capture_age_s,visual_age_at_first_verified_s,source_group_id,appearance_config_sha256""".replace("\n","").split(",")
SEGMENT_FIELDS="""trial_id,method,kind,start_step,end_step,start_sim_time_s,end_sim_time_s,duration_s,unique_exposures,first_last_exposure_span_s,
qualified_contact_sampled_exposures,first_last_contact_sampled_exposure_span_s,longest_consecutive_exposures,tactile_sample_count,contact_modes,
first_frame_id,last_frame_id""".replace("\n","").split(",")


def run(root, raw, supervision, output):
    output.mkdir(parents=True,exist_ok=True)
    physics=list(physics_rows(raw/"trajectory.jsonl"))
    decisions=rows(raw/"decisions/coobservation_candidate.jsonl")
    deliveries=rows(raw/"tactile/abstract_deliveries.jsonl")
    tracker_home=(raw/"vision").resolve()
    frames=rows(tracker_home/"frames.jsonl")
    tracker=rows(tracker_home/"tracking_q1.jsonl")
    detections={r["frame_id"]:r for r in rows(tracker_home/"detections.jsonl")}
    truth_rows=rows(supervision) if supervision else []
    require(len({x["source_step"] for x in physics})==len(physics) and
            len({x["source_step"] for x in decisions})==len(decisions) and
            len({x["frame_id"] for x in frames})==len(frames),"Duplicate decision, frame, or physics source")
    names={d["run_id"] for d in decisions+frames+physics}
    require(len(names)<=1,"Mixed actual trial identities")
    trial=next(iter(names),None)
    by_step={x["source_step"]:x for x in physics}
    decision_step={x["source_step"]:x for x in decisions}
    sampled={x["frame_uid"]:x for x in frames}
    tactile_index={d["sample_id"]:d for d in deliveries}
    pred={(x["frame_id"],x["method"]):x for x in tracker}
    truth={x["frame_id"]:x for x in truth_rows}
    require(len(pred)==len(tracker) and len(truth)==len(truth_rows), "Duplicate prediction or truth identity")
    quality={}
    support={}
    truth_refs={}
    det_quality={}
    missing_truth=0
    for frame in frames:
        fid=frame["frame_id"]
        vr=truth.get(fid)
        matched=bool(vr and vr.get("rgb_matches_online",False) and vr.get("depth_matches_online",False))
        tr_mask=None
        tr_ref=None
        if matched:
            require(frame["source_step"]==vr["source_step"] and
                    frame["capture_state_sha256"]==vr["snapshot_sha256"], "Supervision snapshot differs")
            for folder in (supervision.parent, supervision.parent.parent, root):
                path=folder/vr["visible_mask"]["path"]
                if path.is_file():
                    tr_mask=checked_mask(folder,vr["visible_mask"])
                    tr_ref={"path":str(path.relative_to(root)),"sha256":vr["visible_mask"]["sha256"]}
                    break
            require(tr_mask is not None,"Native visible mask path unlocated")
        else:
            missing_truth+=1
        truth_refs[fid]=tr_ref
        support[fid]=matched
        dt= detections.get(fid,{})
        det_mask=dt.get("mask")
        det_quality[fid]=iou(checked_mask(tracker_home,det_mask),tr_mask) if det_mask and matched else None
        for method in METHODS:
            pr=pred.get((fid,method),{})
            ref=pr.get("mask")
            quality[fid,method]=iou(checked_mask(tracker_home,ref),tr_mask) if ref and matched else None
    events=[]
    uses=defaultdict(list)
    for i,row in enumerate(physics):
        step=row["source_step"]
        decision=decision_step.get(step)
        next_row=physics[i+1] if i+1<len(physics) else None
        span=duration(row,next_row)
        mode=side(row)
        methods={}
        for method in METHODS:
            v=decision["visual"].get(method) if decision else None
            t=decision.get("sensed_tactile",{}) if decision else {}
            t_valid=bool(t.get("usable") and t.get("valid_nonzero") and t.get("sample_id"))
            if t.get("usable"):
                packet=tactile_index[t["sample_id"]]
                require(t["sample_step"]==packet["source_step"] and t["delivery_step"]==packet["delivery_step"] and
                        packet["source_step"]<=packet["delivery_step"]<=step and
                        packet["source_time_s"]<=packet["delivery_time_s"]<=row["simulation_time_s"] and
                        packet["receive_monotonic_ns"]<=decision["monotonic_ns"],"Illegal tactile availability")
                require(t_valid==(packet["response_class"]=="valid_nonzero") and
                        0.0<=round(row["simulation_time_s"]-packet["source_time_s"],12)<=.040,
                        "Online tactile availability or age mismatch")
            online=bool(v and v.get("causally_available") and t_valid)
            if decision:
                require(online==(method in decision["online_candidate_methods"]),"Recorded online availability differs")
                require(decision["no_truth_as_online_input"] is True,"Unexpected truth in online input")
            frame=sampled.get(v["frame_uid"]) if v else None
            if v:
                require(frame is not None and frame["frame_uid"]==v["frame_uid"] and
                        frame["source_step"]==v["source_step"] and v["source_step"]<=v["delivery_step"]<=step and
                        v["sample_sim_s"]<=v["delivery_sim_s"]<=row["simulation_time_s"] and
                        v["processing_completed_ns"]<=decision["monotonic_ns"],"Future or wrong visual source")
                if v["causally_available"]:
                    require(v["q1_state"]=="VALID" and v["available"] and 0.0<=v["age_s"]<=.20+1e-12,
                            "Online visual availability or age mismatch")
            capture_mode=side(by_step.get(frame["source_step"],{})) if frame else None
            mask_iou=quality.get((frame["frame_id"],method)) if frame else None
            verified=online and mode is not None and mask_iou is not None and mask_iou>=QUALIFICATION_IOU
            item=dict(step=step,sim_s=row["simulation_time_s"],dt=span,mode=mode,online=online,verified=verified,
                       contact_sampled=capture_mode is not None,
                       frame_id=frame["frame_id"] if frame else None,frame_time=frame["source_time_s"] if frame else None,
                       tactile_id=t.get("sample_id"),visual_age_s=v.get("age_s") if v else None)
            if frame and (online or verified):
                uses[frame["frame_id"],method].append(item)
            methods[method]=item
        events.append(methods)
    per_frame=[]
    for frame in frames:
        fid=frame["frame_id"]
        step=frame["source_step"]
        contact=side(by_step.get(step,{}))
        now=decision_step.get(step,{})
        tact=now.get("sensed_tactile",{})
        for method in METHODS:
            pr=pred.get((fid,method),{})
            ref=pr.get("mask") or {}
            associated=uses[fid,method]
            good=[n for n in associated if n["verified"]]
            listed=[n for n in associated if n["online"]]
            valid_at_capture=bool(next((x for x in good if x["step"]==step),None))
            row=dict(trial_id=trial,frame_id=fid,frame_uid=frame["frame_uid"],source_step=step,
                     simulation_time_s=frame["source_time_s"],phase=frame.get("phase"),method=method,
                     raw_rgb_path=str((tracker_home/frame["rgb_path"]).relative_to(root)) if frame.get("rgb_path") else None,
                     raw_rgb_sha256=frame.get("rgb_sha256"),
                     raw_depth_path=str((tracker_home/frame["depth_path"]).relative_to(root)) if frame.get("depth_path") else None,
                     raw_depth_sha256=frame.get("depth_sha256"),
                     mask_path=str((tracker_home/ref["path"]).relative_to(root)) if ref else None,
                     mask_sha256=ref.get("sha256"),
                     supervision_visible_mask_path=(truth_refs[fid] or {}).get("path"),
                     supervision_visible_mask_sha256=(truth_refs[fid] or {}).get("sha256"),
                     truth_evaluable=support[fid],mask_iou=quality[fid,method],detector_mask_iou=det_quality[fid],
                     detector_status=frame.get("detection_status"),detector_scheduled=frame.get("detection_scheduled"),
                     q1_state=pr.get("q1_state"),q1_reason=pr.get("q1_reason"),
                     offline_q1_class=quality_class(pr,quality[fid,method]),evidence_kind=pr.get("evidence_kind"),
                     anchor_frame_id=pr.get("last_detector_frame_id"),active_contact_at_exposure=bool(contact),
                     left_support=contact in ("left_only","bilateral"),right_support=contact in ("right_only","bilateral"),
                     online_candidate_at_capture=any(x["step"]==step for x in listed),
                     offline_qualified_at_capture=valid_at_capture,
                     online_candidate_any_associated_decision=bool(listed),verified_any_associated_decision=bool(good),
                     first_online_associated_step=listed[0]["step"] if listed else None,last_online_associated_step=listed[-1]["step"] if listed else None,
                     first_verified_associated_step=good[0]["step"] if good else None,last_verified_associated_step=good[-1]["step"] if good else None,
                     sensed_tactile_at_capture_id=tact.get("sample_id"),sensed_tactile_at_capture_age_s=tact.get("age_s"),
                     visual_age_at_first_verified_s=good[0]["visual_age_s"] if good else None,
                     source_group_id=by_step.get(step,{}).get("source_group_id"),
                     appearance_config_sha256=frame.get("appearance",{}).get("config_sha256"))
            per_frame.append(row)
    segments=[]
    totals={}
    force_rows=[r for r in physics if active_contacts(r)]
    for method in METHODS:
        per_method=[e[method] for e in events]
        variants={}
        for kind,key,unique in (("online_candidate","online",False),("offline_verified","verified",False),
                             ("online_atomic_by_exposure","online",True),("offline_atomic_by_exposure","verified",True)):
            section=split_segments(per_method,lambda o, k=key:o[k],lambda o,u=unique:o["frame_id"] if u else None)
            variants[kind]=[as_segment(trial,method,kind,g) for g in section]
            segments.extend(variants[kind])
        offline=variants["offline_verified"]
        online=variants["online_candidate"]
        reached=any(x["longest_consecutive_exposures"]>=TARGET_EXPOSURES and
                    x["first_last_contact_sampled_exposure_span_s"]>=TARGET_SPAN_S for x in offline)
        window=[x for x in per_method if force_rows and
                force_rows[0]["source_step"]<=x["step"]<=force_rows[-1]["source_step"]]
        interruptions=split_segments(window,lambda o:not o["verified"],lambda o:None)
        proof=[r for r in per_frame if r["method"]==method and r["verified_any_associated_decision"]]
        qualified=[r for r in proof if r["active_contact_at_exposure"]]
        category=Counter(r["offline_q1_class"] for r in per_frame if r["method"]==method)
        nbad=sum(x for k,x in category.items() if k.startswith("BAD_"))
        ngood=sum(x for k,x in category.items() if k.startswith("GOOD_"))
        values=dict(goal_met=reached,online_exposures=sum(r["method"]==method and r["online_candidate_any_associated_decision"] for r in per_frame),
                    verified_exposures_any_source=len(proof),verified_contact_sampled_exposures=len(qualified),
                    first_last_qualified_exposure_span_s=round(qualified[-1]["simulation_time_s"]-qualified[0]["simulation_time_s"],12) if qualified else 0,
                    longest_consecutive_qualified_exposures=max((x["longest_consecutive_exposures"] for x in offline),default=0),
                    online_total_s=round(sum(x["duration_s"] for x in online),12),
                    longest_online_s=max((x["duration_s"] for x in online),default=0.),
                    offline_verified_total_s=round(sum(x["duration_s"] for x in offline),12),
                    longest_offline_verified_s=max((x["duration_s"] for x in offline),default=0.),
                    longest_interruption_within_contact_span_s=round(max((sum(x["dt"] for x in g) for g in interruptions),default=0.),12),
                    verified_tactile_samples=len({x["tactile_id"] for x in per_method if x["verified"]}),
                    unique_verified_contact_exposure_modes=dict(Counter(side(by_step[r["source_step"]]) for r in qualified)),
                    verified_contact_exposure_evidence=dict(Counter(r["evidence_kind"] for r in qualified)),
                    q1_all_exposure_counts=dict(category),q1_bad_denominator=nbad,q1_good_denominator=ngood,
                    q1_false_accept_rate=category["BAD_ACCEPT"]/nbad if nbad else None,
                    q1_false_reject_rate=category["GOOD_REJECT"]/ngood if ngood else None)
        totals[method]=values
    stop_path=raw/"decisions/stop_summary.json"
    stop=read(stop_path) if stop_path.is_file() else {}
    stop_events=rows(raw/"decisions/stop_receipts.jsonl")
    def event(name):
        return next((e for e in stop_events if e["event"]==name),None)
    active_nonzero=[p for p in deliveries if p["response_class"]=="valid_nonzero"]
    first_contact=next((r for r in physics if active_contacts(r,False)),None)
    onset=event("r0_contact_confirmed")
    requested=event("stop_request_origin")
    takeover=event("hold_reference_written")
    confirmed=event("physical_stop_confirmed")
    save(output/"events_timeline.json",{"trial_id":trial,"first_solver_finger_contact":contact_event(first_contact),
         "first_guarded_pad_force":contact_event(force_rows[0] if force_rows else None),
         "first_nonzero_tactile_delivery":active_nonzero[0] if active_nonzero else None,
         "r0_contact_confirmed":onset,"stop_request":requested,"hold_takeover_write":takeover,
         "first_held_feedback":event("hold_feedback_confirmed"),"physical_stop_confirmed":confirmed,
         "contact_loss":event("contact_lost_after_latch"),
         "deltas_seconds":{"physical_contact_to_nonzero_delivery":
             round(active_nonzero[0]["delivery_time_s"]-first_contact["simulation_time_s"],12) if first_contact and active_nonzero else None,
             "request_to_actual_takeover":round(takeover["simulation_time_s"]-requested["simulation_time_s"],12) if requested and takeover else None,
             "request_to_verified_feedback_stop":round(confirmed["simulation_time_s"]-requested["simulation_time_s"],12) if requested and confirmed else None},
         "measured_coordinate_additional_closing_m":stop.get("maximum_post_request_measured_closing_m"),
         "additional_commanded_opening_decrease_after_takeover_m":stop.get("commanded_additional_closing_after_committed_takeover_m")})
    table(output/"exposure_evaluation.csv",per_frame,EXPOSURE_FIELDS)
    table(output/"coobservation_segments.csv",segments,SEGMENT_FIELDS)
    status=("PASS" if any(v["goal_met"] for v in totals.values()) else
            "PARTIAL" if any(v["verified_exposures_any_source"] for v in totals.values()) else
            "NO_QUALIFIED_COOBSERVATION" if physics else "NOT_RUN")
    values={"status":status,"trial_id":trial,"suggested_diagnostic_targets":{"minimum_consecutive_contact_exposure_count":TARGET_EXPOSURES,
        "minimum_first_last_exposure_span_s":TARGET_SPAN_S,"mask_iou_minimum":QUALIFICATION_IOU},
        "scope":"simulation-derived single carton proxy", "new_independent_initializations":0,
        "raw_physical_boundary_count":len(physics),"causally_logged_decision_count":len(decisions),
        "formal_exposure_count":len(frames),"contact_sampled_exposure_count":sum(bool(side(by_step.get(x["source_step"],{}))) for x in frames),
        "supervision_missing_or_raster_unmatched_exposure_count":missing_truth,
        "nominal_delivered_abstract_samples":len(deliveries),"nonzero_delivered_abstract_samples":len(active_nonzero),
        "guarded_active_force_steps":len(force_rows),"guarded_contact_side_boundary_counts":dict(Counter(side(r) for r in force_rows)),
        "per_method":totals, "formal_m0_m6":"HOLD","online_unchanged_by_offline_supervision":True,
        "exposure_window_convention":"contact-sampled unique actual exposure ID; eligible current decisions can reference pre-contact exposure, reported separately",
        "duration_convention":"left-hold each observed decision only to next contiguous actual 2ms physical boundary; atomic intervals split at new exposure, expiry, rejection or tactile loss; final boundary has zero extra duration"}
    save(output/"coobservation_summary.json",values)
    return values


if __name__=="__main__":
    a=argparse.ArgumentParser(description=__doc__)
    a.add_argument("--root",required=True,type=Path)
    a.add_argument("--run",type=Path)
    a.add_argument("--supervision",type=Path)
    a.add_argument("--output",type=Path)
    arg=a.parse_args()
    project=arg.root.resolve(strict=True)
    run_dir=(project/(arg.run or "raw/contact_attempt_001")).resolve()
    nominal_supervision=(project/arg.supervision).resolve(strict=True) if arg.supervision else None
    out_dir=(project/(arg.output or "results/coobs")).resolve()
    print(json.dumps(run(project,run_dir,nominal_supervision,out_dir),ensure_ascii=False,indent=2))
