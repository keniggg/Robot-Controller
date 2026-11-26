"""Read-only tactile/R0 and first-contact STOP archive verification."""
import argparse
import hashlib
import json
from pathlib import Path


def read(path):
    return json.loads(path.read_bytes())


def rows(path):
    return [json.loads(line) for line in path.read_bytes().splitlines() if line]


def sha(path):
    digest=hashlib.sha256()
    with path.open("rb") as stream:
        for block in iter(lambda:stream.read(1048576),b""):
            digest.update(block)
    return digest.hexdigest()


def require(condition, note):
    if not condition:
        raise ValueError(note)


def audit(tactile, decisions=None):
    summary=read(tactile/"tactile_summary.json")
    for file,digest in summary["artifact_sha256"].items():
        require(sha(tactile/file)==digest, "Tactile raw-partition hash mismatch: "+file)
    raw=rows(tactile/"abstract_samples.jsonl")
    delivery=rows(tactile/"abstract_deliveries.jsonl")
    estimates=rows(tactile/"r0_decisions.jsonl")
    by_source={p["source_step"]:p for p in raw}
    delivered={p["source_step"]:p for p in delivery}
    require(len(by_source)==len(raw)==summary["samples_attempted"]==len(estimates)==summary["r0_decisions"],
            "R0 and sample counts do not match")
    require(len(delivery)==len(delivered)==summary["packets_delivered"], "Duplicate/missing actual deliveries")
    origin=summary["source_step_origin"]
    cadence=summary["sampling_every_steps"]
    require([p["source_step"] for p in raw] ==
            list(range(origin+cadence,summary["last_source_step"]+1,cadence)), "Actual 100 Hz sample cadence changed")
    for p in delivery:
        s=by_source[p["source_step"]]
        clocks=[p[k] for k in ("source_monotonic_ns","delivery_monotonic_ns","publish_monotonic_ns","receive_monotonic_ns")]
        require(clocks==sorted(clocks) and p["source_step"]==p["delivery_step"] and
                p["source_time_s"]==p["delivery_time_s"] and s["attempt_status"]=="scheduled" and
                all(p[k]==s[k] for k in ("source_time_s","source_tick","left","right","valid_left","valid_right")),
                "Abstract sample/delivery clocks or payload changed")
    for expected,r in zip(raw,estimates):
        u=r["legal_input"]
        require(expected["source_step"]==u["decision_step"] and
                r["decision_used_monotonic_ns"]<=r["consumer_finished_monotonic_ns"] and
                r["e04_advisory_only"] is True and r["advice"]["motion_permitted"] is False,
                "Estimator/worker boundary malformed")
        if u["sample_step"] is None:
            require(u["r0_valid"] is False,"R0 fabricated a sample")
            continue
        p=delivered[u["sample_step"]]
        require(u["sample_step"]<=u["delivery_step"]<=u["decision_step"] and
                u["sample_time_s"]<=u["delivery_time_s"]<=u["decision_time_s"] and
                p["sample_id"]==u["sample_id"] and p["receive_monotonic_ns"]<=u["used_monotonic_ns"] and
                p["left"]==u["left"] and p["right"]==u["right"],"Future or changed input reached R0")
        e=r["r0"]["methods"]["R0_quality"]
        if e["decision_valid"]:
            state=int(u["left"]>0.0)+2*int(u["right"]>0.0)
            require(e["contact_state_id"]==state and round(u["decision_time_s"]-u["sample_time_s"],12)<=summary["expiry_s"],
                    "Frozen R0 zero-entry thresholds or frame age differed")
    first=next((d for d in delivery if d["response_class"]=="valid_nonzero"),None)
    require(summary["first_valid_nonzero_delivery"]==first and
            summary["valid_nonzero_delivered"]==sum(d["response_class"]=="valid_nonzero" for d in delivery),
            "Nonzero count or identity changed")
    result={"status":"CAUSAL_TACTILE_ARCHIVE_PASS","samples":len(raw),"deliveries":len(delivery),
            "r0_decisions":len(estimates),"nonzero_abstract_packets":summary["valid_nonzero_delivered"],
            "first_nonzero_source_step":first["source_step"] if first else None,
            "first_nonzero_delivery_sim_time_s":first["delivery_time_s"] if first else None,
            "physical_lift_or_dynamics_rerun":False,"stop":None}
    if decisions is None or not (decisions/"stop_summary.json").is_file():
        return result
    stop=read(decisions/"stop_summary.json")
    receipt_path=decisions/"stop_receipts.jsonl"
    require(sha(receipt_path)==stop["events_sha256"],"STOP raw receipt hash changed")
    events=rows(receipt_path)
    require(all(a["source_step"]<=b["source_step"] and a["wall_ns"]<=b["wall_ns"]
                for a,b in zip(events,events[1:])),"STOP clocks go backwards")
    by_event={}
    for event in events:
        by_event.setdefault(event["event"],[]).append(event)
    def first_event(key):
        return next(iter(by_event.get(key,())),None)
    onset=first_event("r0_contact_confirmed")
    request=first_event("stop_request_origin")
    write=first_event("hold_reference_written")
    feedback=first_event("hold_feedback_confirmed")
    stopped=first_event("physical_stop_confirmed")
    require(stop["request_source_step"]==(request["source_step"] if request else None) and
            stop["takeover_source_step"]==(write["source_step"] if write else None) and
            stop["confirmed_stop_source_step"]==(stopped["source_step"] if stopped else None),
            "STOP summary and actual receipt differ")
    if onset:
        packets_by_id={p["sample_id"]:p for p in delivery}
        p=packets_by_id[onset["tactile_sample_id"]]
        require(p["response_class"]=="valid_nonzero" and p["delivery_step"]<=onset["source_step"] and
                request and request["source_step"]==onset["source_step"] and onset["wall_ns"]<=request["wall_ns"],
                "Confirmed contact has no legal nonzero prior tactile")
        if onset["required_independent_count"]==2:
            pause=first_event("unilateral_closure_paused")
            prior=packets_by_id[pause["tactile_sample_id"]]
            require(p["source_step"]-prior["source_step"]==cadence and pause["state"]==onset["state"],
                    "Unilateral did not confirm on two independent consecutive tactile packets")
    if write:
        require(request["source_step"]==write["source_step"] and request["wall_ns"]<=write["wall_ns"] and
                list(write["reference"])==stop["exact_grip_stop_readback"]["frozen_reference"] and
                stop["commanded_additional_closing_after_committed_takeover_m"]==0.0 and
                stop["executed_original_close_resumed_count"]==0,"STOP did not commit exact last control")
    if feedback:
        require(write and feedback["effective_write_source_step"]==write["source_step"] and
                feedback["source_step"]==write["source_step"]+1 and write["wall_ns"]<=feedback["wall_ns"],
                "HOLD feedback incorrectly associated with original write")
    if stopped:
        speed_key_names=("left_joint_speed_m_s","right_joint_speed_m_s","coordinate_opening_speed_m_s")
        require(feedback and stopped["source_step"]>=feedback["source_step"] and
                stopped["source_step"]-stopped["qualifying_start_source_step"]>=25 and
                all(abs(stopped[k])<=0.0001 for k in speed_key_names),
                "STOP confirmation does not meet inherited slide feedback bounds")
    result["stop"]={key:stop[key] for key in ("request_source_step","takeover_source_step","confirmed_stop_source_step",
                                             "maximum_post_request_measured_closing_m","termination_reason")}
    return result


if __name__=="__main__":
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("--tactile",required=True,type=Path)
    p.add_argument("--decisions",type=Path)
    a=p.parse_args()
    print(json.dumps(audit(a.tactile,a.decisions),ensure_ascii=False,indent=2))
