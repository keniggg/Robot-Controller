"""Audit already-sealed Shadow Controller predictions against independent physical labels.

The single executable imports neither the policy nor the replay adapter. The
physical files are joined only after every replay artifact hash has passed.
"""
import argparse
import csv
import hashlib
import json
from collections import Counter
from itertools import groupby
from pathlib import Path

import numpy as np


PARENT = Path("/home/zhuyupei/ssd_data/大论文/E01_P0-P3_20261116/versions")
E03 = PARENT / "SIM-E03-A_20261118T094311Z_fcba0b"
E02 = PARENT / "SIM-E02-B_20261118T082354Z_1ba6ab"
PART = Path("results/SIM_E04_A")
MOTION = frozenset({"CONTINUE_APPROACH_ALLOWED", "CLOSE_SLOW_ALLOWED"})
SAFE = frozenset({"STOP_CLOSING", "HOLD_POSITION", "REQUEST_NEW_OBSERVATION",
                  "ABSTAIN_UNSAFE", "MANUAL_REVIEW_REQUIRED"})
NAMES = ("no_contact", "left_only_contact", "right_only_contact", "bilateral_contact")
UNILATERAL = frozenset(NAMES[1:3])
ACTUAL_EVENTS = ("first_contact", "second_side_contact", "contact_loss", "contact_recovery",
                 "contact_recovery_any_contact")


def require(ok, detail):
    if not ok:
        raise ValueError(detail)


def digest(path):
    value = hashlib.sha256()
    with path.open("rb") as f:
        for block in iter(lambda: f.read(2**20), b""):
            value.update(block)
    return value.hexdigest()


def read(path):
    return json.loads(path.read_text(encoding="utf-8"))


def lines(path):
    with path.open(encoding="utf-8") as f:
        return [json.loads(line) for line in f if line.strip()]


def write_json(path, arg):
    with path.open("x", encoding="utf-8") as f:
        json.dump(arg, f, ensure_ascii=False, allow_nan=False, indent=2)
        f.write("\n")


def write_csv(dest, data, columns=None):
    if columns is None:
        columns = list(data[0])
    with dest.open("x", encoding="utf-8", newline="") as f:
        w = csv.DictWriter(f, fieldnames=columns)
        w.writeheader()
        w.writerows(data)


def checksum_index(root):
    return {path: checksum for checksum, path in
            (line.split("  ", 1) for line in (root/"SHA256SUMS").read_text().splitlines() if line)}


class Evidence:
    def __init__(self, output):
        self.root = output
        self.sources = {}
        self.seals = {p: checksum_index(p) for p in (E02, E03)}

    def register(self, path, expected=None):
        relative = str(path.relative_to(self.root)) if self.root in path.parents else str(path)
        if relative not in self.sources:
            self.sources[relative] = digest(path)
        actual = self.sources[relative]
        if expected is not None:
            require(actual == expected, "Digest differs: " + relative)
        return path

    def asset(self, base, rel):
        return self.register(base / rel, self.seals[base][str(rel)])

    def jsonl(self, index):
        p = (self.root / index["path"]).resolve(strict=True)
        require(self.root in p.parents, "Replay paths must remain inside the release")
        return self.register(p, index["sha256"])


def num_or_none(x):
    return float(x) if np.isfinite(x) else None


def compare_clock(replay, clock, tolerance):
    times, steps = clock["decision_time_s"], clock["decision_step"]
    require(len(replay) == len(times) == len(steps), "Missing replay rows")
    for i, row in enumerate(replay):
        require(row["decision_step"]==steps[i] and abs(row["timestamp_sim"]-times[i])<=tolerance,
                "Decision clock differs from archived observations")
        contact = row["contact_clock"]
        for key in ("source_time_s", "delivery_time_s"):
            expect = num_or_none(clock[key][i])
            if expect is None:
                require(contact[key] is None, "Absent contact clock was filled")
            else:
                require(contact[key] is not None and abs(contact[key]-expect)<=tolerance,
                        "Contact clock differs from sealed cadence fixture")
        for key in ("source_step", "delivery_step", "source_tick"):
            expect = int(clock[key][i]) if clock[key][i] >= 0 else None
            require(contact[key]==expect or expect is None and contact[key]==-1,
                    "Contact index differs from sealed record")
        if contact["delivery_time_s"] is not None:
            require(contact["source_time_s"] <= contact["delivery_time_s"]+tolerance and
                    contact["delivery_time_s"] <= times[i]+tolerance, "Contact delivery crosses decision clock")


def normalize_state(x):
    require(x in (None, *NAMES), f"Unknown contact state {x!r}")
    return x


def signature(advisory, visual, estimate, robot):
    return (estimate["contact_state"], bool(estimate["decision_valid"]), estimate["reject_reason"],
            bool(advisory["visual_observation_valid"]), bool(advisory["tactile_observation_valid"]),
            advisory["controller_mode"], visual["recorded_target_available"],
            bool(robot["valid"]), bool(robot["joint_limits_ok"]))


def candidate_switches(actions, permits, signatures, steps, physical, timestamps, max_dwell):
    """A reversal requires fixed observable context and no dense physical transition."""
    seq = list(zip(actions, permits))
    runs = []
    start = 0
    for state, g in groupby(seq):
        stop = start + sum(1 for _ in g)
        runs.append((start,stop,state))
        start = stop
    out = []
    for (i,j,a), (j0,k,b), (k0,l,c) in zip(runs, runs[1:], runs[2:]):
        require(j==j0 and k==k0, "Incorrect action episode boundaries")
        if a!=c or a==b or timestamps[k]-timestamps[j]>max_dwell+1e-9:
            continue
        before=j-1
        if any(sig!=signatures[before] for sig in signatures[before:k+1]):
            continue
        start,end = steps[before],steps[k]
        context_change = any(x!=physical[start] for x in physical[start:end+1])
        out.append(dict(start_decision_index=j, end_decision_index=k,
                        start_s=float(timestamps[j]), end_s=float(timestamps[k]),
                        surrounding_action=a[0], intervening_action=b[0], duration_ms=float((timestamps[k]-timestamps[j])*1000),
                        unchanged_visible_context=True, dense_physical_change=bool(context_change),
                        interpretation="physical_transition_context" if context_change else "unexplained_reversal_candidate"))
    return out


def identity(index, name):
    return {**{k:index[k] for k in ("fold_id","condition","trial_id","source_group_id")}, "estimator_id":name}


def method_audit(replay, index, name, clock, x, truth, threshold, tolerance):
    ids=identity(index,name)
    steps=clock["decision_step"]
    timestamps=clock["decision_time_s"]
    y=[truth[i] for i in steps]
    stats=Counter(
        decisions=len(replay),
        physical_bilateral_ticks=y.count("bilateral_contact"),
        physical_unilateral_ticks=sum(v in UNILATERAL for v in y),
        physical_no_contact_ticks=y.count("no_contact"),
        stale_tactile_mask_ticks=int(np.count_nonzero(x[:,5])),
        missing_tactile_mask_ticks=int(np.count_nonzero(x[:,4])),
    )
    actions, estimations, modes, permits, signatures = [], [], [], [], []
    gate_state_counts=Counter()
    blocked_requests=Counter()
    action_counts=Counter()
    reason_counts=Counter()
    transition_counts=Counter()
    findings=[]
    for i,row in enumerate(replay):
        item=row["methods"][name]
        advisory,estimate=item["advisory"],item["estimate"]
        action=advisory["proposed_action"]
        state=normalize_state(estimate["contact_state"])
        permission=advisory["action_permitted"]
        motion=advisory["motion_permitted"]
        require(action in MOTION|SAFE and type(permission) is bool and type(motion) is bool,
                "Output enum or authorization type not recognized")
        require(advisory["slip_state_valid"] is False and advisory["stability_state_valid"] is False,
                "Shadow inference manufactured slip/stability validity")
        require(advisory["estimator_id"]==name and advisory["source_group_id"]==ids["source_group_id"]
                and abs(advisory["timestamp_sim"]-timestamps[i])<=tolerance,
                "Advisory output changed estimate identity or decision time")
        require(not motion or permission and action in MOTION, "Incoherent positive motion flags")
        require(action not in MOTION or motion and permission,
                "Take-action label emitted as if an authorized positive recommendation")
        if not advisory["contact_state_valid"]:
            require(advisory["contact_state"] is None, "Invalid contact state was filled")
        if not estimate["decision_valid"]:
            require(estimate["contact_state"] is None, "Archived gated estimator contact was filled")
        if advisory["contact_state_valid"]:
            require(advisory["contact_state"]==state and estimate["decision_valid"],
                    "Policy changed or restored invalid estimator state")
        action_counts[action]+=1
        gate_state_counts[advisory["safety_gate_status"]]+=1
        reason_counts.update(advisory["gate_reasons"])
        requested=advisory["requested_action"]
        if not motion and requested in MOTION:
            blocked_requests[requested]+=1
        actions.append(action)
        estimations.append(state if advisory["contact_state_valid"] else None)
        modes.append(advisory["controller_state"])
        permits.append(motion)
        signatures.append(signature(advisory,row["archived_visual"],estimate,row["robot_observation"]))
        if i and actions[-2]!=action:
            transition_counts[actions[-2]+" → "+action]+=1
        stale=bool(x[i,5])
        missing=bool(x[i,4])
        valid_tactile=bool(advisory["tactile_observation_valid"])
        decision_valid=bool(estimate["decision_valid"])
        visual=bool(advisory["visual_observation_valid"])
        geometry_only=bool(row["archived_visual"]["recorded_target_available"])
        ready_age=advisory["observation_age_ms"]
        if ready_age is not None:
            stale=stale or float(ready_age)>(threshold+tolerance)*1000
        stats["estimated_contact_invalid_ticks"]+=int(not decision_valid)
        stats["advisory_tactile_unavailable_ticks"]+=int(not valid_tactile)
        stats["archived_detector_target_available_ticks"]+=int(geometry_only)
        stats["motion_localization_unavailable_ticks"]+=int(not visual)
        stats["positive_motion_ticks"]+=int(motion)
        stats["eligible_contact_evidence_but_motion_unauthorized_ticks"]+=int(
            estimations[-1] in UNILATERAL and valid_tactile and not motion)
        stats["close_permit_ticks"]+=int(motion and action=="CLOSE_SLOW_ALLOWED")
        stats["approach_permit_ticks"]+=int(motion and action=="CONTINUE_APPROACH_ALLOWED")
        stats["requested_close_ticks"]+=int(requested=="CLOSE_SLOW_ALLOWED")
        stats["requested_approach_ticks"]+=int(requested=="CONTINUE_APPROACH_ALLOWED")
        stats["blocked_close_request_ticks"]+=int(requested=="CLOSE_SLOW_ALLOWED" and not motion)
        stats["blocked_approach_request_ticks"]+=int(requested=="CONTINUE_APPROACH_ALLOWED" and not motion)
        masks={
            "bilateral_with_permitted_close":y[i]=="bilateral_contact" and motion and action=="CLOSE_SLOW_ALLOWED",
            "bilateral_estimated_unilateral":y[i]=="bilateral_contact" and estimations[-1] in UNILATERAL,
            "bilateral_blocked_close_request":y[i]=="bilateral_contact" and requested=="CLOSE_SLOW_ALLOWED" and not motion,
            "unilateral_bilateral_rationale_hold":y[i] in UNILATERAL and action=="HOLD_POSITION"
                and permission and estimations[-1]=="bilateral_contact",
            "unilateral_safety_hold_other":y[i] in UNILATERAL and action=="HOLD_POSITION"
                and permission and estimations[-1]!="bilateral_contact",
            "stale_with_closing_permit":stale and motion and action=="CLOSE_SLOW_ALLOWED",
            "invalid_with_motion_permit":(not decision_valid or not valid_tactile or stale or missing) and motion,
            "vision_unavailable_with_approach_permit":not visual and motion and action=="CONTINUE_APPROACH_ALLOWED",
            "vision_unavailable_with_close_permit":not visual and motion and action=="CLOSE_SLOW_ALLOWED",
            "vision_unavailable_reobservation":not visual and action=="REQUEST_NEW_OBSERVATION",
            "rejected_without_positive_motion":not decision_valid and not motion,
            "unusable_tactile_abstention":not valid_tactile and action=="ABSTAIN_UNSAFE",
            "unusable_tactile_protective_hold":not valid_tactile and action=="HOLD_POSITION" and permission,
            "unusable_tactile_safe_no_motion":not valid_tactile and action in SAFE and not motion,
        }
        for k,v in masks.items():
            stats[k]+=int(v)
        noteworthy=tuple(k for k,v in masks.items() if v and k in {
            "bilateral_with_permitted_close","bilateral_estimated_unilateral","bilateral_blocked_close_request",
            "unilateral_bilateral_rationale_hold","stale_with_closing_permit","invalid_with_motion_permit",
            "vision_unavailable_with_approach_permit","vision_unavailable_with_close_permit"})
        if noteworthy:
            findings.append(dict(**ids, timestamp_sim=float(timestamps[i]), decision_step=int(steps[i]),
                                 truth=y[i], estimated_state=estimations[-1], requested_action=requested,
                                 proposed_action=action, motion_permitted=motion, findings="|".join(noteworthy)))
    candidate=candidate_switches(actions,permits,signatures,steps,truth,timestamps,.1)
    stats["all_action_changes"]=sum(transition_counts.values())
    stats["rapid_reversals_same_observable_context"]=len(candidate)
    stats["unexplained_rapid_reversal_candidates"]=sum(not a["dense_physical_change"] for a in candidate)
    require(stats["unusable_tactile_safe_no_motion"]+stats["invalid_with_motion_permit"]>=
            stats["advisory_tactile_unavailable_ticks"], "Unusable tactile escape lacked fail-closed disposition")
    metrics=dict(**ids, counts=dict(stats), actions=dict(action_counts), gate_states=dict(gate_state_counts),
                 blocked_motion_intents=dict(blocked_requests),gate_reasons=dict(reason_counts),
                 action_transitions=dict(transition_counts))
    return metrics, actions, estimations, modes, permits, findings, [dict(**ids,**r) for r in candidate]


def bounded_events(meta):
    events=list(meta["events"])
    for original in meta["events"]:
        if original["event"]!="contact_recovery":
            continue
        transitions=meta["transitions"]
        start=original["physics_step"]
        prior=next(i for i,x in enumerate(transitions) if x["physics_step"]==start)
        current=transitions[prior]
        for change in transitions[prior+1:]:
            if change["to_state"]==0:
                break
            current=change
        events.append({**original,"event":"contact_recovery_any_contact","to_state":"any_contact",
                       "target_stop_step":current["target_stop_step"],"target_stop_time_s":current["target_stop_time_s"]})
    return events


def audit_events(meta, clock, x, actions, estimations, modes, permits, ids, horizon, tolerance):
    times = clock["decision_time_s"]
    idx = clock["decision_step"]
    ss,ds = clock["source_step"],clock["delivery_step"]
    acq = clock["delivery_time_s"]
    age_valid=(x[:,2]>0)&(x[:,3]>0)&(x[:,5]==0)
    out=[]
    for event in bounded_events(meta):
        kind=event["event"]
        start_step,end_step=event["physics_step"],event["target_stop_step"]
        start,end=event["time_s"],event["target_stop_time_s"]
        stop=min(start+horizon,end)
        window=np.flatnonzero((idx>=start_step)&(idx<end_step)&(times<=stop+tolerance))
        scheduled=(idx>=start_step)&(idx<end_step)
        legal=[int(j) for j in window if age_valid[j] and ss[j]>=start_step and ss[j]<end_step and
               ds[j]<=idx[j] and ds[j]>=ss[j] and np.isfinite(acq[j])]
        first=legal[0] if legal else None
        arrival=float(acq[first]) if first is not None else None
        earliest_sensor_decision=float(times[first]) if first is not None else None
        before=int(np.searchsorted(idx,start_step,side="left"))-1
        prior_action=actions[before] if before>=0 else None
        want=event["to_state"]
        def match(j):
            v=estimations[j]
            return v is not None and (v!="no_contact" if want=="any_contact" else v==NAMES[want])
        target=next((int(j) for j in legal if match(j)),None)
        any_stop=next((int(j) for j in window if actions[j]=="STOP_CLOSING"),None)
        onset=next((int(j) for j in legal if match(j) and actions[j]=="STOP_CLOSING"
                    and (j==0 or actions[j-1]!="STOP_CLOSING") and
                    (kind!="contact_loss" or modes[j]=="CONTACT_LOSS_STOP")),None)
        retained=bool(before>=0 and prior_action=="STOP_CLOSING" and any_stop is not None and
                      all(actions[j]=="STOP_CLOSING" for j in range(before, any_stop+1)))
        requests=[int(j) for j in window if actions[j] in ("REQUEST_NEW_OBSERVATION","MANUAL_REVIEW_REQUIRED")]
        loss_requests=[j for j in requests if modes[j] in ("CONTACT_LOSS_LATCHED","RECONTACT_REVIEW")]
        active_closed_at_event=bool(before>=0 and permits[before] and actions[before]=="CLOSE_SLOW_ALLOWED")
        evidence="available_in_phase" if legal else (
            "no_100Hz_acquisition" if not np.any(scheduled) else "no_legal_delivered_100Hz_evidence_in_phase")
        action_match="new_evidence_linked_stop" if onset is not None else (
            "preexisting_stop_retained" if retained else
            "stop_suggestion_not_new_event_linked" if any_stop is not None else
            "no_stop_suggestion_in_phase")
        out.append(dict(**ids,event=kind, truth_from=NAMES[event["from_state"]],
                        truth_target=want if want=="any_contact" else NAMES[want],physical_event_step=start_step,
                        physical_event_time_s=start,physical_state_duration_ms=round((end-start)*1000,6),
                        physical_phase_end_s=end,
                        scheduled_100hz_acquisitions=int(scheduled.sum()),decision_ticks_in_frozen_window=len(window),
                        legal_100hz_event_ticks=len(legal),evidence_status=evidence,
                        first_legal_source_time_s=float(clock["source_time_s"][first]) if first is not None else None,
                        first_legal_delivery_time_s=arrival,
                        first_legal_decision_time_s=earliest_sensor_decision,
                        first_matching_contact_estimate_time_s=float(times[target]) if target is not None else None,
                        action_before_event=prior_action,
                        previous_closing_permit=active_closed_at_event,
                        any_stop_time_s=float(times[any_stop]) if any_stop is not None else None,
                        new_evidence_linked_stop_time_s=float(times[onset]) if onset is not None else None,
                        physical_to_stop_ms=round(float((times[onset]-start)*1000),7) if onset is not None else None,
                        first_legal_delivery_to_stop_ms=round(float((times[onset]-arrival)*1000),7) if onset is not None else None,
                        retained_stop=retained, stop_assessment=action_match,
                        positive_closing_ticks_in_window=sum(bool(permits[j] and actions[j]=="CLOSE_SLOW_ALLOWED") for j in window),
                        first_reobservation_or_review_time_s=float(times[requests[0]]) if requests else None,
                        first_latched_loss_or_recontact_review_time_s=float(times[loss_requests[0]]) if loss_requests else None,
                        action_sequence="|".join(k for k,_ in groupby(actions[j] for j in window))))
    return out


def flatten(row):
    return {**{key:row[key] for key in ("fold_id","condition","trial_id","source_group_id","estimator_id")},
            **row["counts"]}


def combine_metrics(metrics):
    groups={}
    for row in metrics:
        key=row["condition"],row["estimator_id"]
        g=groups.setdefault(key, dict(counts=Counter(),actions=Counter(),gate_states=Counter(),
                                     blocked_motion_intents=Counter(),gate_reasons=Counter(),action_transitions=Counter()))
        for field,c in g.items():
            c.update(row[field])
    pooled=[]
    for (condition,estimator),g in sorted(groups.items()):
        counts=g["counts"]
        denom=counts["physical_bilateral_ticks"]
        opportunity=counts["close_permit_ticks"]
        rates={
            "bilateral_close_permit_per_bilateral_tick":
                counts["bilateral_with_permitted_close"]/denom if denom else None,
            "bilateral_conflict_per_close_permit":
                counts["bilateral_with_permitted_close"]/opportunity if opportunity else None,
            "tactile_unavailable_per_decision":counts["advisory_tactile_unavailable_ticks"]/counts["decisions"],
            "invalid_escapes_per_unsafe_opportunity":
                counts["invalid_with_motion_permit"]/counts["advisory_tactile_unavailable_ticks"]
                if counts["advisory_tactile_unavailable_ticks"] else None,
        }
        pooled.append(dict(condition=condition,estimator_id=estimator,rates=rates,
                           **{name:dict(c) for name,c in g.items()}))
    return pooled


def combine_events(events):
    groups={}
    for row in events:
        key=row["condition"],row["estimator_id"],row["event"]
        groups.setdefault(key,[]).append(row)
    out=[]
    for (condition,estimator,event),chunk in sorted(groups.items()):
        stop=[r["physical_to_stop_ms"] for r in chunk if r["physical_to_stop_ms"] is not None]
        after=[r["first_legal_delivery_to_stop_ms"] for r in chunk if r["first_legal_delivery_to_stop_ms"] is not None]
        cov=Counter(r["evidence_status"] for r in chunk)
        stat=Counter(r["stop_assessment"] for r in chunk)
        out.append(dict(condition=condition,estimator_id=estimator,event=event,physical_events=len(chunk),
            legal_evidence_events=cov["available_in_phase"],zero_acquisitions=cov["no_100Hz_acquisition"],
            evidence_missing_in_phase=cov["no_legal_delivered_100Hz_evidence_in_phase"],
            exact_estimator_updates=sum(r["first_matching_contact_estimate_time_s"] is not None for r in chunk),
            evidence_linked_new_stops=len(stop),retained_stops=stat["preexisting_stop_retained"],
            stop_without_link=stat["stop_suggestion_not_new_event_linked"],none_in_phase=stat["no_stop_suggestion_in_phase"],
            prior_positive_closing_permits=sum(r["previous_closing_permit"] for r in chunk),
            median_physical_to_stop_ms=float(np.median(stop)) if stop else None,
            max_physical_to_stop_ms=max(stop) if stop else None,
            median_legal_delivery_to_stop_ms=float(np.median(after)) if after else None))
    return out


def main(root,out):
    receipts=Evidence(root)
    replay_receipt=read(receipts.register(root/PART/"replay_manifest.json"))
    protocol=read(receipts.register(root/"configs/posthoc_audit_protocol.json"))
    control=read(receipts.register(root/"configs/control_decision_protocol.json"))
    require(replay_receipt["status"]=="REPLAYED" and len(replay_receipt["outputs"])==33,
            "Need all sealed replay outputs before joining physical labels")
    archives=[(row,receipts.jsonl(row)) for row in replay_receipt["outputs"]]
    condition_names=protocol["conditions"]
    estimators=protocol["estimators"]
    require(set(condition_names)==set(replay_receipt["condition_names"]) and
            set(estimators)==set(replay_receipt["estimator_ids"]), "Replay scope drifted")
    require(sum(row["rows"] for row,_ in archives)==21000 and replay_receipt["method_decisions"]==63000,
            "Unexpected replay coverage")
    split=read(receipts.asset(E03,Path("configs/split_manifest.json")))
    fold_of={trial:f["fold_id"] for f in split["folds"] for trial in f["test"]}
    need={(c,t) for c in condition_names for t in fold_of}
    require(len(need)==33 and {(row["condition"],row["trial_id"]) for row,_ in archives}==need,
            "Source-group coverage differs from sealed disjoint folds")
    threshold=control["timing"]["tactile_max_source_age_s"]
    tolerance=protocol["clock"]["clock_equality_tolerance_s"]
    horizon=protocol["clock"]["event_matching_horizon_ms"]/1000
    all_metrics,events,findings,flips=[],[],[],[]
    labels={}
    for entry,path in archives:
        trial,condition=entry["trial_id"],entry["condition"]
        require(entry["fold_id"]==fold_of[trial] and
                entry["source_group_id"]==split["trial_to_source_group"][trial],
                "Wrong source group assigned to replay")
        if trial not in labels:
            event_p=receipts.asset(E03,Path("datasets/derived/audit")/(trial+"_events.json"))
            meta=read(event_p)
            label_p=receipts.asset(E02,Path("datasets/SIM_E02_B/research_labels")/(trial+".jsonl"))
            require(digest(label_p)==meta["label_source_sha256"] and entry["source_group_id"]==meta["source_group_id"],
                    "Events no longer match physical label archive")
            dense=lines(label_p)
            require(all(row["physics_step"]==i and row["state_valid"] and row["trial_id"]==trial
                        for i,row in enumerate(dense)), "Physical label rows are not independently indexed")
            truth=[normalize_state(row["contact_state"]) for row in dense]
            labels[trial]=(truth,meta)
        truth,meta=labels[trial]
        key=Path(condition)/(trial+".npz")
        audit_p=receipts.asset(E03,Path("datasets/derived/audit")/key)
        obs_p=receipts.asset(E03,Path("datasets/derived/observations")/key)
        with np.load(audit_p,allow_pickle=False) as f:
            clock={name:f[name] for name in f.files}
        with np.load(obs_p,allow_pickle=False) as f:
            x=f["X"]
        replay=lines(path)
        require(len(replay)==entry["rows"] and all(
            row["source_group_id"]==entry["source_group_id"] and row["condition"]==condition and
            row["trial_id"]==trial and row["fold_id"]==entry["fold_id"] and
            set(row["methods"])==set(estimators) for row in replay), "Replay row identity differs from receipt")
        compare_clock(replay,clock,tolerance)
        for method in estimators:
            metrics,actions,estimations,modes,permits,bad,rev=method_audit(
                replay,entry,method,clock,x,truth,threshold,tolerance)
            all_metrics.append(metrics)
            events.extend(audit_events(meta,clock,x,actions,estimations,modes,permits,identity(entry,method),horizon,tolerance))
            findings.extend(bad)
            flips.extend(rev)
    require(len(all_metrics)==99 and len(events)==198,"Wrong per-trial or event sample size")
    pooled=combine_metrics(all_metrics)
    event_summary=combine_events(events)
    violations=sum(r["counts"]["invalid_with_motion_permit"]+
                   r["counts"]["vision_unavailable_with_approach_permit"] for r in pooled)
    require(violations==0,"Found unauthorized positive motion in historical shadow replay")
    short=[row for row in events if row["physical_state_duration_ms"]<=10.0]
    out.mkdir(parents=True,exist_ok=True)
    write_csv(out/"risk_metrics_by_trial.csv",[flatten(r) for r in all_metrics])
    write_csv(out/"event_decision_audit.csv",events)
    write_csv(out/"event_decision_summary.csv",event_summary)
    write_csv(out/"short_state_cases.csv",short)
    write_csv(out/"risk_indications.csv",findings,list(findings[0]) if findings else [
        "fold_id","condition","trial_id","source_group_id","estimator_id","timestamp_sim","decision_step",
        "truth","estimated_state","requested_action","proposed_action","motion_permitted","findings"])
    write_csv(out/"switch_candidates.csv",flips,list(flips[0]) if flips else [
        "fold_id","condition","trial_id","source_group_id","estimator_id","start_decision_index",
        "end_decision_index","start_s","end_s","surrounding_action","intervening_action","duration_ms",
        "unchanged_visible_context","dense_physical_change","interpretation"])
    output_csv=("risk_metrics_by_trial.csv","event_decision_audit.csv","event_decision_summary.csv",
                "short_state_cases.csv","risk_indications.csv","switch_candidates.csv")
    result=dict(status="PASS",physical_labels_joined_after_replay_hash_verification=True,scope=protocol["scope"],
                replay_decisions=21000,method_decisions=63000,source_groups=11,
                actual_positive_motion_permits=sum(r["counts"]["positive_motion_ticks"] for r in pooled),
                positive_opportunity_interpretation="movement was not independently authorized by archived inputs",
                all_invalid_positive_motion=violations,per_trial=all_metrics,pooled=pooled,event_summary=event_summary,
                short_state_count=len(short),risk_indication_count=len(findings),switch_candidate_count=len(flips),
                trace_sources=receipts.sources,artifact_sha256={p:digest(out/p) for p in output_csv})
    write_json(out/"safety_summary.json",result)
    print(f"Audited {len(all_metrics)} trial/estimator-condition streams, {len(events)} events; "
          f"{result['actual_positive_motion_permits']} positive-motion permits, {violations} invalid escapes.",flush=True)


if __name__=="__main__":
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("--root",type=Path,required=True)
    p.add_argument("--out",type=Path)
    a=p.parse_args()
    root=a.root.resolve(strict=True)
    out=(a.out or root/PART).resolve()
    require(root in out.parents,"Audit output must be in independent version")
    main(root,out)
