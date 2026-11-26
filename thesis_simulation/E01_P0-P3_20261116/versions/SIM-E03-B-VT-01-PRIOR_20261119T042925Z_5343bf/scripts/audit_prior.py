"""Reconcile archived observation and decision clocks without rendering, inference, or motion."""
from bisect import bisect_right
from collections import Counter
from datetime import datetime, timezone
from pathlib import Path
import argparse
import csv
import hashlib
import json
import math
import shutil
import subprocess

VERSIONS=Path("/home/zhuyupei/ssd_data/大论文/E01_P0-P3_20261116/versions")
BASE=VERSIONS/"SIM-E03-B-VT-01_20261119T024013Z_06829a"
ROI=VERSIONS/"SIM-E03-B-VT-01-ROI_20261119T040556Z_12de62"
COOBS=VERSIONS/"SIM-E03-B-VT-01-COOBS_20261119T034834Z_13c301"
COHORT="E02B_CARTON_REAL_001_PROXY"
DT=.002
CLOCK_TOL=5e-9
EVENTS=("first_physical_contact","first_valid_nonzero_tactile_sample","first_valid_nonzero_tactile_delivery",
        "first_archived_decision_referencing_tactile","archive_end_context")


def need(test,message):
    if not test:
        raise RuntimeError(message)


def now():
    return datetime.now(timezone.utc).isoformat()


def sha(path):
    h=hashlib.sha256()
    with Path(path).open("rb") as f:
        for block in iter(lambda:f.read(1<<20),b""):
            h.update(block)
    return h.hexdigest()


def read(path):
    return json.loads(Path(path).read_text(encoding="utf-8"))


def rows(path):
    with Path(path).open(encoding="utf-8") as f:
        return [json.loads(line) for line in f if line.strip()]


def dump(path,data):
    with path.open("x",encoding="utf-8") as f:
        json.dump(data,f,ensure_ascii=False,allow_nan=False,indent=2)
        f.write("\n")


def jsonl(path,data):
    with path.open("x",encoding="utf-8") as f:
        for row in data:
            f.write(json.dumps(row,ensure_ascii=False,allow_nan=False)+"\n")


def csv_write(path,data):
    with path.open("x",newline="",encoding="utf-8") as f:
        writer=csv.DictWriter(f,fieldnames=list(data[0]))
        writer.writeheader()
        writer.writerows(data)


def storage(root):
    need(root.parent==VERSIONS and root.name.startswith("SIM-E03-B-VT-01-PRIOR_"),"Unexpected release path")
    out=subprocess.check_output(["findmnt","-J","-T",str(VERSIONS),"-o","TARGET,SOURCE,FSTYPE,UUID,OPTIONS"])
    d,=json.loads(out)["filesystems"]
    need(d["target"]=="/home/zhuyupei/ssd_data" and d["uuid"]=="32eb02e3-31f1-42c4-9b1a-6af81f5751e3"
         and d["fstype"]=="ext4" and "rw" in d["options"].split(","),"Expected writable SSD")
    return d


def archives():
    return {str(path):sha(path) for root in (BASE,ROI,COOBS)
            for path in (root/"SHA256SUMS",root/"experiment_manifest.json",root/"evidence_ledger.csv")
            if path.is_file()}


class Sources:
    def __init__(self):
        self.sums={}
        self.checked={}

    def bind(self,root,relative):
        p=(root/relative).resolve(strict=True)
        need(root in p.parents,"Input outside frozen archive")
        if str(p) not in self.checked:
            if root not in self.sums:
                self.sums[root]=dict(line.split("  ",1)[::-1] for line in (root/"SHA256SUMS").read_text().splitlines())
            digest=sha(p)
            need(digest==self.sums[root].get(p.relative_to(root).as_posix()),"Checksum mismatch "+str(p))
            self.checked[str(p)]=digest
        return p


def s(k):
    return round(k*DT,9) if k is not None else None


def age(k,from_step):
    return s(k-from_step) if k is not None and from_step is not None else None


def clock(k,t):
    return type(k) is int and type(t) in (int,float) and math.isfinite(t) and abs(k*DT-t)<CLOCK_TOL


def usable_value(row):
    ratio=row["predicted_support_depth_valid_ratio"]
    return (row["detection_scheduled"] and row["detection_status"]=="detected"
            and row["prediction_valid"] and row["rgbd_available"] and bool(row["prediction_mask"])
            and type(ratio) in (int,float) and math.isfinite(ratio))


def quality(row,cfg):
    return usable_value(row) and row["predicted_support_depth_valid_ratio"]>=cfg["positive_visual_depth_score_candidate"]


def touch_valid(packet,now_step,cfg):
    chans=(packet["left"],packet["right"])
    return (packet["valid_left"] and packet["valid_right"] and
            packet["source_step"]<=packet["delivery_step"]<=now_step and
            age(now_step,packet["source_step"])<=cfg["tactile_age_s"] and
            all(type(x) in (int,float) and math.isfinite(x) for x in chans))


def nonzero(packet):
    return any(packet[k]>0 for k in ("left","right"))


def vsnapshot(frame,k):
    if frame is None:
        return None
    return {"frame_id":frame["frame_id"],"source_step":frame["source_step"],
            "source_time_s":s(frame["source_step"]),"delivery_step":frame["delivery_step"],
            "delivery_time_s":s(frame["delivery_step"]),"age_s":age(k,frame["source_step"]),
            "clock_scope":frame["delivery_scope"],"actual_online_inference_delivery_time_s":frame["real_online_inference_delivery_time_s"],
            "rgbd_available":frame["rgbd_available"],"detection_status":frame["detection_status"],
            "prediction_valid":frame["prediction_valid"],"prediction_mask":frame["prediction_mask"],
            "mask_depth_valid_fraction":frame["predicted_support_depth_valid_ratio"],
            "prediction_confidence":frame["confidence"],
            "observed_quantity":"visible surface centroid in source camera optical coordinates",
            "surface_centroid_camera_optical_m":frame["surface_centroid_camera_optical_m"]}


def classify(k,onset,last_ok,last_sampled_quality,last_positive,cfg):
    if k is None:
        return None,"anchor_not_present"
    if onset is None:
        return None,"no_contact_event_to_evaluate"
    if last_ok is None:
        if last_sampled_quality is not None:
            reason="sampling_exists_delivery_pending_or_unverified"
        elif last_positive is not None:
            reason="delivered_prediction_fails_quality"
        else:
            reason="no_delivered_legal_history"
        return "按现有规则拒用",reason
    if last_ok["source_step"]>=onset:
        return "按现有规则拒用","latest_qualified_exposure_not_precontact"
    if age(k,last_ok["source_step"])>cfg["visual_time_age_candidate_s"]:
        return "按现有规则拒用","expired_precontact_prediction"
    # This outcome is a review obligation in a corpus with fresh candidates. The
    # current audit provides no certified same-quantity error reference or limit.
    return "证据不足，不能判为可用","diagnostic_pass_requires_independent_error_evidence"


class Timeline:
    def __init__(self,frames,cfg):
        self.cameras=[f for f in frames if f["delivery_step"] is not None]
        self.qualified=[f for f in self.cameras if quality(f,cfg)]
        self.positive=[f for f in self.cameras if f["prediction_valid"]]
        self.sampled_good=[f for f in frames if quality(f,cfg)]
        self.ready = [(stream,[f["delivery_step"] for f in stream]) for stream in
                      (self.cameras,self.qualified,self.positive)]
        self.source_good=[f["source_step"] for f in self.sampled_good]
        for frames0,clock0 in self.ready:
            need(all(a<b for a,b in zip(clock0,clock0[1:])),"Camera deliveries nonmonotone")
        self.cfg=cfg

    def snapshot(self,k,onset):
        if k is None:
            return {"latest_rgbd_or_camera_frame":None,"latest_delivered_quality_prediction":None,
                    "latest_delivered_prediction_regardless_of_depth":None,"latest_sampled_quality_pending":None,
                    "diagnostic_eligible":False,"decision_class":None,"reason":"anchor_not_present"}
        last=[]
        for stream,steps in self.ready:
            i=bisect_right(steps,k)-1
            found=stream[i] if i>=0 else None
            if found:
                need(found["source_step"]<=found["delivery_step"]<=k,"Future visual packet")
            last.append(found)
        camera,good,pred=last
        i=bisect_right(self.source_good,k)-1
        sampled=self.sampled_good[i] if i>=0 else None
        pending=sampled if sampled and (sampled["delivery_step"] is None or sampled["delivery_step"]>k) else None
        status,reason=classify(k,onset,good,pending,pred,self.cfg)
        return {"latest_rgbd_or_camera_frame":vsnapshot(camera,k),
                "latest_delivered_quality_prediction":vsnapshot(good,k),
                "latest_delivered_prediction_regardless_of_depth":vsnapshot(pred,k),
                "latest_sampled_quality_pending":vsnapshot(pending,k),
                "diagnostic_eligible":bool(good and onset is not None and good["source_step"]<onset and
                                           age(k,good["source_step"])<=self.cfg["visual_time_age_candidate_s"]),
                "decision_class":status,"reason":reason}


def safe_touch_ref(k,row,touch,by_delivery,cfg):
    i=bisect_right(by_delivery,k)-1
    packet=touch[i] if i>=0 else None
    archived=row["tactile"]
    if packet is None:
        need(archived["source_step"] is None and not archived["both_valid"],"Invented tactile reference")
        return False
    need((packet["source_step"],packet["delivery_step"])==(archived["source_step"],archived["delivery_step"]),
         "Recorded tactile packet is not the latest legal delivery")
    need(packet["source_step"]<=packet["delivery_step"]<=k and
         clock(archived["source_step"],archived["source_time_s"]) and clock(archived["delivery_step"],archived["delivery_time_s"]),
         "Invalid tactile read timestamps")
    stamped=age(k,packet["source_step"])
    for side in ("left","right"):
        valid=packet["valid_"+side] and stamped<=cfg["tactile_age_s"]
        need(archived[side+"_valid"]==valid and archived[side]==(packet[side] if valid else None),"Tactile value or freshness differs")
    need(archived["age_s"]==stamped and archived["both_valid"]==touch_valid(packet,k,cfg),"Recorded tactile quality disagrees")
    return archived["both_valid"]


def verify_vision_ref(k,row,look,cfg):
    recorded=row["vision"]
    snapshot=look.snapshot(k,None)
    camera=snapshot["latest_rgbd_or_camera_frame"]
    pos=snapshot["latest_delivered_prediction_regardless_of_depth"]
    for prefix,expected in (("",camera),("history_",pos)):
        for output,source in (("source_step","source_step"),("delivery_step","delivery_step"),
                              ("frame_id","frame_id"),("age_s","age_s")):
            need(recorded[prefix+output]==(expected[source] if expected else None),
                 "Recorded camera/positive lookup mismatch "+prefix+output)
    if camera is None:
        need(not recorded["current_candidate_valid"],"Missing raw exposure marked fresh")
        return
    expected=bool(camera["rgbd_available"] and camera["prediction_valid"] and
                  camera["mask_depth_valid_fraction"] is not None and
                  camera["mask_depth_valid_fraction"]>=cfg["positive_visual_depth_score_candidate"] and
                  camera["age_s"]<=cfg["visual_time_age_candidate_s"])
    need(recorded["current_candidate_valid"]==expected,"Archived current vision qualification differs")


def export_event(identity,event,k,lookup,onset,packet,decision,context):
    snap=lookup.snapshot(k,onset)
    return {**identity,"event":event,"anchor_step":k,"anchor_time_s":s(k),
            "is_a_decision_tick_anchor":event=="first_archived_decision_referencing_tactile" and k is not None,
            "event_time_domain":"archived MuJoCo integer step",
            "first_physical_contact_step_offline":onset,"physical_contact_label_offline_at_anchor":context,
            "first_valid_nonzero_abstract_tactile_packet_event_context":packet,
            "archived_decision_tactile":decision["tactile"] if decision else None,
            "archived_decision_current_vision_valid":decision["vision"]["current_candidate_valid"] if decision else None,
            **snap}


def leaf(event,which,key):
    row=event[which]
    return row[key] if row else None


def one(source,entry,cfg):
    name=entry["name"]
    src_id=entry["source_id"]
    path=Path(entry["observation_path"])
    sup=Path("datasets/supervision/per_source")/src_id
    links={p.stem:source.bind(BASE,p) for p in (path/"visual_events.jsonl",path/"abstract_deliveries.jsonl",
             path/"tactile_attempts.jsonl",path/"paired_decisions.jsonl",sup/"physics_labels.jsonl")}
    public_link=source.bind(BASE,Path("datasets/public_physics")/(src_id+".jsonl"))
    labels=rows(links["physics_labels"])
    public=rows(public_link)
    need(len(labels)==len(public) and all(
        j==l["step"]==p["step"] and clock(j,l["time_s"]) and clock(j,p["time_s"])
        for j,(l,p) in enumerate(zip(labels,public))),"Public/supervision clock alignment failed: "+name)
    end=len(labels)-1
    frames=rows(links["visual_events"])
    touch=rows(links["abstract_deliveries"])
    attempts=rows(links["tactile_attempts"])
    decisions=rows(links["paired_decisions"])
    need(all(clock(f["source_step"],f["source_time_s"]) and 0<=f["source_step"]<=end and
             (f["delivery_step"] is None or clock(f["delivery_step"],f["delivery_time_s"])
              and f["source_step"]<=f["delivery_step"]<=end)
             for f in frames),"Malformed vision clock: "+name)
    need(all(clock(f["source_step"],f["source_time_s"]) and clock(f["delivery_step"],f["delivery_time_s"])
             and 0<=f["source_step"]<=f["delivery_step"]<=end for f in touch),"Malformed tactile delivery clock: "+name)
    deliveries=[p["delivery_step"] for p in touch]
    need(all(a<b for a,b in zip(deliveries,deliveries[1:])) and
         all(a["source_step"]<b["source_step"] for a,b in zip(touch,touch[1:])),"Nominal tactile delivery/source order changed")
    try_lookup={r["physics_step"]:r for r in attempts}
    need(len(try_lookup)==len(attempts),"Duplicate tactile attempts")
    for p in touch:
        r=try_lookup[p["source_step"]]
        need(r["attempt_status"]=="delivered" and r["delivery_step"]==p["delivery_step"] and
             clock(r["physics_step"],r["timestamp_sim"]) and clock(r["delivery_step"],r["delivery_timestamp_sim"]),
             "Archived tactile delivery lacked verified original attempt")
    lookup=Timeline(frames,cfg)
    valid_deliveries=[p for p in touch if touch_valid(p,p["delivery_step"],cfg)]
    first=next((p for p in valid_deliveries if nonzero(p)),None)
    first_label=next((l for l in labels if l["label_valid"] and l["contact_label"]!="no_contact"),None)
    onset=first_label["step"] if first_label else None
    clock_stride=round(cfg["decision_interval_s"]/DT)
    need([r["decision_step"] for r in decisions]==list(range(0,end+1,clock_stride)),
         "Decision time grid differs: "+name)
    ident={"source_id":src_id,"source_group":entry["source_group"],"trial":src_id.split("__",1)[1]}
    audited=[]
    first_decision=None
    for row in decisions:
        k=row["decision_step"]
        need(clock(k,row["decision_time_s"]) and row["public_physics_step"]==k,"Decision lacks aligned physics step")
        eligible_touch=safe_touch_ref(k,row,touch,deliveries,cfg)
        verify_vision_ref(k,row,lookup,cfg)
        if first is not None and first_decision is None and eligible_touch and (
            row["tactile"]["source_step"],row["tactile"]["delivery_step"]
        )==(first["source_step"],first["delivery_step"]):
            first_decision=row
        if labels[k]["label_valid"] and labels[k]["contact_label"]!="no_contact":
            snap=lookup.snapshot(k,onset)
            good=snap["latest_delivered_quality_prediction"]
            current=row["vision"]
            audited.append({**ident,"decision_step":k,"decision_time_s":s(k),"physical_contact_offline":labels[k]["contact_label"],
                "archived_current_vision_candidate_valid":current["current_candidate_valid"],"archived_rgbd_age_s":current["age_s"],
                "prior_frame_id":good["frame_id"] if good else None,"prior_source_step":good["source_step"] if good else None,
                "prior_delivery_step":good["delivery_step"] if good else None,"prior_age_s":good["age_s"] if good else None,
                "tactile_valid":eligible_touch,"tactile_nonzero":eligible_touch and nonzero(row["tactile"]),
                "diagnostic_pass":snap["diagnostic_eligible"],"decision_class":snap["decision_class"],"reason":snap["reason"]})
    events_steps=[onset,first["source_step"] if first else None,first["delivery_step"] if first else None,
                  first_decision["decision_step"] if first_decision else None,end]
    events=[export_event(ident,event,k,lookup,onset,first,first_decision if (index==3) else None,
                         labels[k]["contact_label"] if k is not None and labels[k]["label_valid"] else None)
            for index,(event,k) in enumerate(zip(EVENTS,events_steps))]
    contacted,touchsample,touchdelivery,use,archive=events
    lg="latest_delivered_quality_prediction"
    rgb="latest_rgbd_or_camera_frame"
    delayed=[vsnapshot(f,None) for f in lookup.sampled_good if onset is not None and f["source_step"]<onset and
             (f["delivery_step"] is None or f["delivery_step"]>onset)]
    # The ledger records the causal last good frame. The offline contact label
    # only classifies whether its exposure predated onset; it never selects it.
    summary={**ident,"clock_audit":"PASS_ARCHIVED_ONLY","native_exposures":len(frames),
             "native_contact_exposures":sum(labels[f["source_step"]]["label_valid"] and labels[f["source_step"]]["contact_label"]!="no_contact" for f in frames),
             "quality_passing_delivered_exposures":len(lookup.qualified),
             "contact_quality_passing_exposures":sum(labels[f["source_step"]]["contact_label"]!="no_contact" for f in lookup.qualified),
             "archived_decisions":len(decisions),"archived_contact_decisions":len(audited),
             "archived_decisions_with_current_valid_vision":sum(r["vision"]["current_candidate_valid"] for r in decisions),
             "tactile_valid_zero_deliveries":sum(not nonzero(p) for p in valid_deliveries),
             "tactile_valid_nonzero_deliveries":sum(nonzero(p) for p in valid_deliveries),
             "tactile_invalid_deliveries":len(touch)-len(valid_deliveries),
             "tactile_attempts_not_delivered":sum(r["attempt_status"]!="delivered" for r in attempts),
             "tactile_missing_or_invalid_decisions":sum(not r["tactile"]["both_valid"] for r in decisions),
             "first_contact_step":onset,"first_contact_s":s(onset),
             "first_contact_label":first_label["contact_label"] if first_label else None,
             "first_valid_nonzero_touch_sample_step":events_steps[1],"first_valid_nonzero_touch_sample_s":s(events_steps[1]),
             "first_valid_nonzero_touch_delivery_step":events_steps[2],"first_valid_nonzero_touch_delivery_s":s(events_steps[2]),
             "first_referencing_decision_step":events_steps[3],"first_referencing_decision_s":s(events_steps[3]),
             "touch_sample_to_delivery_s":age(events_steps[2],events_steps[1]),
             "touch_delivery_to_referencing_decision_s":age(events_steps[3],events_steps[2]),
             "physical_contact_to_first_nonzero_touch_sample_s":age(events_steps[1],onset),
             "physical_contact_to_first_nonzero_touch_delivery_s":age(events_steps[2],onset),
             "physical_contact_to_first_touch_reference_s":age(events_steps[3],onset),
             "left_abstract_response":first["left"] if first else None,"right_abstract_response":first["right"] if first else None,
             "left_touch_flag_valid":first["valid_left"] if first else None,"right_touch_flag_valid":first["valid_right"] if first else None,
             "last_quality_frame_archive_end_id":leaf(archive,lg,"frame_id"),
             "last_quality_frame_archive_end_source_s":leaf(archive,lg,"source_time_s"),
             "last_quality_frame_archive_end_delivery_step":leaf(archive,lg,"delivery_step"),
             "last_quality_pred_at_contact_id":leaf(contacted,lg,"frame_id"),
             "last_quality_pred_at_contact_source_step":leaf(contacted,lg,"source_step"),
             "last_quality_pred_at_contact_source_s":leaf(contacted,lg,"source_time_s"),
             "last_quality_pred_at_contact_delivery_step":leaf(contacted,lg,"delivery_step"),
             "prior_age_at_contact_s":leaf(contacted,lg,"age_s"),
             "last_quality_pred_at_touch_sample_id":leaf(touchsample,lg,"frame_id"),
             "last_quality_pred_at_touch_sample_source_step":leaf(touchsample,lg,"source_step"),
             "last_quality_pred_at_touch_sample_delivery_step":leaf(touchsample,lg,"delivery_step"),
             "prior_age_at_touch_sample_s":leaf(touchsample,lg,"age_s"),
             "last_quality_pred_at_touch_delivery_id":leaf(touchdelivery,lg,"frame_id"),
             "last_quality_pred_at_touch_delivery_source_step":leaf(touchdelivery,lg,"source_step"),
             "last_quality_pred_at_touch_delivery_delivery_step":leaf(touchdelivery,lg,"delivery_step"),
             "prior_age_at_touch_delivery_s":leaf(touchdelivery,lg,"age_s"),
             "last_quality_pred_at_touch_reference_id":leaf(use,lg,"frame_id"),
             "last_quality_pred_at_touch_reference_source_step":leaf(use,lg,"source_step"),
             "last_quality_pred_at_touch_reference_delivery_step":leaf(use,lg,"delivery_step"),
             "prior_age_at_first_touch_reference_s":leaf(use,lg,"age_s"),
             "latest_rgbd_age_at_contact_s":leaf(contacted,rgb,"age_s"),
             "latest_rgbd_age_at_touch_delivery_s":leaf(touchdelivery,rgb,"age_s"),
             "latest_rgbd_age_at_first_touch_reference_s":leaf(use,rgb,"age_s"),
             "delayed_or_unverified_precontact_quality_predictions":len(delayed),
             "contact_decisions_with_diagnostic_eligible_prior":sum(r["diagnostic_pass"] for r in audited),
             "contact_anchor_reason":contacted["reason"],"tactile_delivery_anchor_reason":touchdelivery["reason"],
             "first_touch_decision_anchor_reason":use["reason"],
             "overall_prior_outcome":use["decision_class"] if use["decision_class"] else "证据不足，不能判为可用",
             "overall_prior_reason":use["reason"] if first_decision else
                                      "no_physical_contact_no_touch_anchor" if onset is None else "no_verified_tactile_reference"}
    return summary,events,audited,{"source":ident,"precontact_exposure_delivery_after_onset_or_unknown":delayed,
                                  "inputs":{k:str(v) for k,v in links.items()},"public_physics":str(public_link)}


def run(root):
    mount=storage(root)
    need(shutil.disk_usage(VERSIONS).free>100*1024**2,"Insufficient SSD reserve")
    root.mkdir(exist_ok=False)
    for p in ("audit","configs","datasets","reports","results","scripts","logs"):
        (root/p).mkdir()
    dump(root/"audit/storage.json",mount)
    dump(root/"audit/archive_manifests_start.json",archives())
    source=Sources()
    cfg_path=source.bind(BASE,"configs/diagnostic_protocol.json")
    cfg=read(cfg_path)
    need(cfg["visual_time_age_candidate_s"]==.2 and cfg["tactile_age_s"]==.04 and
         cfg["positive_visual_depth_score_candidate"]==.5,"Frozen diagnostic thresholds differ")
    registry=source.bind(BASE,"datasets/source_group_registry.csv")
    for p in ("reports/SIM-E03-B-VT-01_视触觉同步数据验收报告.md","reports/SIM-E03-B-VT-01_正式M0-M6数据准入评估.md"):
        source.bind(BASE,p)
    with registry.open(newline="",encoding="utf-8") as f:
        groups=[r for r in csv.DictReader(f) if r["cohort"]==COHORT and r["condition"]=="nominal"]
    need(len(groups)==len({r["source_group"] for r in groups})==11,"Incorrect nominal cohort")
    roi=read(source.bind(ROI,"results/roi_summary.json"))
    source.bind(ROI,"reports/SIM-E03-B-VT-01_冻结YOLO候选与固定关注区域诊断.md")
    need(roi["A_contact_terminal_stages"]=={"confidence_threshold":9} and roi["B_contact_qualified"]==0,"Prior ROI negative evidence differed")
    coobs=read(source.bind(COOBS,"results/coobservation_status.json"))
    need(coobs["status"]=="BLOCKED_AT_GATE_1","Original gate status changed")
    dump(root/"configs/archived_prior_audit_scope.json",{
        "freeze_utc":now(),"source_registry":str(registry),"archived_protocol":str(cfg_path),
        "dt_s":DT,"visual_diagnostic_age_s":cfg["visual_time_age_candidate_s"],
        "tactile_diagnostic_age_s":cfg["tactile_age_s"],"visual_predicted_support_depth_min":cfg["positive_visual_depth_score_candidate"],
        "holdout_cohort":COHORT,"condition":"nominal","frames_ranked_by_legal_delivery_after_quality_only":True,
        "precontact_requires_strict_exposure_before_onset":True,"contact_interpretation_scope":"independent offline scoring only",
        "valid_nonzero_tactile":"both archived side flags and 0.040 s validity; at least one response strictly positive",
        "runtime_inference_rendering_and_steps":0,"roi_data_role":"negative result literature inside experiment; no imported predictions",
    })
    per_source,timeline,contact_decisions,lineage=[],[],[],[]
    for trial in groups:
        p,e,d,l=one(source,trial,cfg)
        per_source.append(p)
        timeline.extend(e)
        contact_decisions.extend(d)
        lineage.append(l)
    view=next(r for r in per_source if r["trial"]=="view_contact_01")
    need(tuple(view[k] for k in ("last_quality_pred_at_contact_source_s","first_contact_s",
         "first_valid_nonzero_touch_delivery_s","prior_age_at_contact_s","prior_age_at_touch_delivery_s",
         "latest_rgbd_age_at_touch_delivery_s"))==(6.,9.922,9.930,3.922,3.930,.008),"Representative clocks differ")
    csv_write(root/"results/source_group_reconciliation.csv",per_source)
    jsonl(root/"datasets/anchor_event_timeline.jsonl",timeline)
    csv_write(root/"results/contact_decision_prior_coverage.csv",contact_decisions)
    dump(root/"audit/source_lineage.json",{"checked_input_sha256":source.checked,"source_groups":lineage})
    columns=("native_exposures","native_contact_exposures","quality_passing_delivered_exposures",
             "contact_quality_passing_exposures","archived_decisions","archived_contact_decisions",
             "archived_decisions_with_current_valid_vision","tactile_valid_zero_deliveries","tactile_valid_nonzero_deliveries",
             "tactile_invalid_deliveries","tactile_attempts_not_delivered","tactile_missing_or_invalid_decisions",
             "delayed_or_unverified_precontact_quality_predictions","contact_decisions_with_diagnostic_eligible_prior")
    summary={k:sum(r[k] for r in per_source) for k in columns}
    summary.update({
        "physical_source_groups":len(per_source),
        "physical_source_groups_with_contact":sum(r["first_contact_step"] is not None for r in per_source),
        "physical_source_groups_with_any_quality_visual":sum(r["quality_passing_delivered_exposures"]>0 for r in per_source),
        "physical_source_groups_with_first_valid_nonzero_touch_reference":sum(r["first_referencing_decision_step"] is not None for r in per_source),
        "physical_source_groups_with_prior_at_first_touch_decision":sum(r["last_quality_pred_at_touch_reference_id"] is not None for r in per_source),
        "physical_source_groups_with_eligible_prior_at_contact_decisions":sum(r["contact_decisions_with_diagnostic_eligible_prior"]>0 for r in per_source),
        "source_group_outcomes":dict(Counter(r["overall_prior_outcome"] for r in per_source)),
        "source_group_reasons":dict(Counter(r["overall_prior_reason"] for r in per_source)),
        "contact_decision_reasons":dict(Counter(r["reason"] for r in contact_decisions)),
        "archive_source_clock_group_status":dict(Counter(r["clock_audit"] for r in per_source)),
        "events_exported_including_missing_anchors":len(timeline),
        "eligible_prior_accuracy_checks":sum(r["diagnostic_pass"] for r in contact_decisions),
        "control_accuracy_evidence_established":False,"online_visual_delivery_observed":False,
        "new_inference_calls":0,"new_rendered_frames":0,"new_training_calls":0,"new_mj_steps":0,"new_dynamic_trials":0,
        "original_gate_status":"BLOCKED_AT_GATE_1","carton_dynamic_admission":"NOT_ENTERED","formal_M0_M6":"HOLD"})
    dump(root/"results/prior_coverage_summary.json",summary)
    print(json.dumps(summary,ensure_ascii=False))


if __name__=="__main__":
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("--root",required=True,type=Path)
    run(p.parse_args().root)
