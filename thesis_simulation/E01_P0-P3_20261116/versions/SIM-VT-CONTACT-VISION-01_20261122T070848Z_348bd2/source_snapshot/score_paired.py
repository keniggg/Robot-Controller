"""Score sealed offline scheduling branches against the same physical exposures and decisions."""
import argparse
import csv
import hashlib
import json
from bisect import bisect_right
from collections import Counter
from pathlib import Path

import cv2
import numpy as np


def records(path):
    with path.open(encoding="utf-8") as stream:
        for line in stream:
            yield json.loads(line)


def digest(path):
    h = hashlib.sha256()
    with path.open("rb") as stream:
        for block in iter(lambda: stream.read(1024 * 1024), b""):
            h.update(block)
    return h.hexdigest()


def csv_file(path, rows):
    assert rows, path
    with path.open("w", encoding="utf-8-sig", newline="") as stream:
        w = csv.DictWriter(stream, fieldnames=list(rows[0]))
        w.writeheader()
        w.writerows(rows)


def save(path, value):
    path.write_text(json.dumps(value, ensure_ascii=False, indent=2, allow_nan=False) + "\n", encoding="utf-8")


def raster(folder, ref):
    if ref is None:
        return None
    name = ref["path"] if isinstance(ref, dict) else ref
    p = folder / name
    if isinstance(ref, dict) and ref.get("sha256"):
        assert digest(p) == ref["sha256"], p
    arr = np.load(p, allow_pickle=False) if p.suffix == ".npy" else cv2.imread(str(p), cv2.IMREAD_GRAYSCALE)
    assert arr is not None and arr.ndim == 2, p
    return arr.astype(bool, copy=False)


def counts(mask, gt):
    if mask is None:
        return None, None, None, None
    assert mask.shape == gt.shape
    tp = int(np.count_nonzero(mask & gt))
    fp = int(np.count_nonzero(mask & ~gt))
    fn = int(gt.sum()) - tp
    return tp, fp, fn, tp / (tp + fp + fn) if tp + fp + fn else None


def quant(values):
    if not values:
        return dict(n=0, total_ms=0., median_ms=None, p95_ms=None, p99_ms=None, max_ms=None)
    v = np.asarray(values, dtype=float)
    assert np.isfinite(v).all() and min(v) >= 0
    return dict(n=len(v), total_ms=float(v.sum()), median_ms=float(np.median(v)), p95_ms=float(np.percentile(v, 95)),
                p99_ms=float(np.percentile(v, 99)), max_ms=float(v.max()))


def contact(row):
    if row["runtime_guard_status"] != "PASS":
        return ""
    sides = {p["finger_side"] for p in row["strict_pad_contacts"] if p.get("target_finger") is True
             and p.get("pad_region_qualified") is True and p.get("active_force_contact") is True
             and p["efc_address"] >= 0 and p["distance_m"] <= 0 and p["normal_force_n"] > 0}
    assert sides <= {"left", "right"}
    return "+".join(sorted(sides))


def ms(end, start):
    assert isinstance(start, int) and isinstance(end, int) and end >= start
    return (end - start) / 1e6


def align_touch(decision, packets):
    reported = decision["sensed_tactile"]
    if not reported["usable"]:
        return None
    packet = packets[reported["sample_id"]]
    assert packet["source_step"] == reported["sample_step"]
    assert packet["delivery_step"] == reported["delivery_step"]
    assert packet["source_step"] <= packet["delivery_step"] <= decision["source_step"]
    assert packet["receive_monotonic_ns"] <= decision["monotonic_ns"]
    assert 0 <= decision["source_step"] - packet["source_step"] <= 20
    assert packet["response_class"] in ("valid_nonzero", "valid_zero")
    assert (packet["response_class"] == "valid_nonzero") == reported["valid_nonzero"]
    return packet


def score_all(root, parent, seal, output):
    trial = parent / "raw/contact_attempt_001"
    receipt=json.loads(seal.read_text(encoding="utf-8"))
    assert receipt["status"]=="PAIR_SEALED" and receipt["a_parent_scientific_mismatches"]==0
    inventory_path=root/"audit/paired_prediction_hashes.csv"
    assert digest(inventory_path)==receipt["inventory_sha256"]
    with inventory_path.open(encoding="utf-8-sig",newline="") as f:
        sealed={r["path"]:r["sha256"] for r in csv.DictReader(f)}
    for name,h in sealed.items():
        if name.startswith(("predictions/","tracking/","region_recovery/")):
            assert digest(root/name)==h, name
    preds = {b: list(records(root / "predictions" / (b + ".jsonl"))) for b in ("A", "B")}
    assert seal.is_file(), seal
    sources = {str(p.relative_to(parent)): digest(p) for p in (
        trial / "decisions/coobservation_candidate.jsonl", trial / "trajectory.jsonl",
        trial / "tactile/abstract_deliveries.jsonl", trial / "vision/frames.jsonl", parent / "supervision/visible_frames.jsonl")}
    parent_manifest=(parent/"SHA256SUMS").read_text(encoding="utf-8").splitlines()
    parent_sha={line.split("  ",1)[1]:line.split("  ",1)[0] for line in parent_manifest}
    assert all(parent_sha[n]==h for n,h in sources.items())
    save(output / "results/score_input_hashes.json", dict(parent_version=parent.name, parent_inputs=sources,
         branch_prediction_hashes={b:digest(root / "predictions" / (b+".jsonl")) for b in preds},
         prediction_seal=seal.relative_to(root).as_posix(), prediction_seal_sha256=digest(seal)))
    visible = list(records(parent / "supervision/visible_frames.jsonl"))
    frames = list(records(trial / "vision/frames.jsonl"))
    phys = {p["source_step"]:(contact(p),p["simulation_time_s"]) for p in records(trial / "trajectory.jsonl")}
    packets = {p["sample_id"]:p for p in records(trial / "tactile/abstract_deliveries.jsonl")}
    assert len(packets)==9490
    csv_file(output / "tactile_alignment/original_tactile_timeline.csv", list(packets.values()))
    ordered_touch=sorted(packets.values(),key=lambda p:p["receive_monotonic_ns"])
    receive_times=[p["receive_monotonic_ns"] for p in ordered_touch]
    real_decisions = {}
    archived_candidate = {}
    archived_usage_disagreements = Counter()
    for d in records(trial / "decisions/coobservation_candidate.jsonl"):
        packet = align_touch(d, packets)
        assert d["source_step"] not in real_decisions and d["no_truth_as_online_input"]
        real_decisions[d["source_step"]] = (packet,d["monotonic_ns"],d["simulation_time_s"])
        archived_candidate[d["source_step"]] = set(d["online_candidate_methods"])
    assert len(visible)==len(frames)==len(preds['A'])==len(preds['B'])==1424
    table, costs, by_branch = [], [], {}
    for i, (frame, vr) in enumerate(zip(frames, visible)):
        assert vr["valid"] and vr["rgb_matches_online"] and vr["depth_matches_online"]
        assert vr["snapshot_sha256"]==frame["capture_state_sha256"] and vr["frame_uid"]==frame["frame_uid"]
        gt = raster(parent, vr["visible_mask"])
        previous_masks = {}
        for b in ("A","B"):
            p = preds[b][i]
            assert p["frame_uid"]==frame["frame_uid"] and p["source_step"]==frame["source_step"]==vr["source_step"]
            assert p["frame_id"]==vr["frame_id"]==frame["frame_id"]==i
            assert p["source_step"] == p["delivery_step"]
            assert p["replay_read_start_ns"] <= p["replay_result_publish_ns"] <= p["replay_receive_ns"] <= p["replay_consume_end_ns"]
            cost = dict(branch=b,frame_id=i,scheduled=p["scheduled"],extra_scheduled=p["extra_scheduled"],
                archive_detector_ms=ms(frame["detector_end_ns"],frame["detector_start_ns"]) if frame["detection_scheduled"] else None,
                extra_inference_ms=(p.get("extra_inference_ns") or 0)/1e6,
                archive_capture_to_consume_ms=ms(frame["consume_end_ns"],frame["capture_start_ns"]),
                offline_read_to_consume_ms=ms(p["replay_consume_end_ns"],p["replay_read_start_ns"]))
            cost["accounted_detector_ms"] = ((cost["archive_detector_ms"] or 0) + cost["extra_inference_ms"]) if p["scheduled"] else None
            cost["additive_capture_to_consume_estimate_ms"] = cost["archive_capture_to_consume_ms"] + cost["extra_inference_ms"]
            costs.append(cost)
            step = p["source_step"]
            # Same physical boundary, using the tactile packet delivered and referenced at its decision.
            at = bisect_right(receive_times,frame["capture_start_ns"]) - 1
            touch = ordered_touch[at] if at >= 0 else None
            if touch is not None:
                assert touch["source_step"]<=touch["delivery_step"]<=step
                if step-touch["source_step"]>20 or touch["response_class"] not in ("valid_zero","valid_nonzero"):
                    touch=None
            decision_touch=real_decisions[step][0]
            for method in ("V1","V2"):
                v=p["methods"][method]
                base,mask = raster(root,v["m0_mask"]),raster(root,v["m3_mask"])
                tp,fp,fn,iou=counts(mask, gt)
                btp,bfp,bfn,biou=counts(base,gt)
                if base is not None and mask is not None:
                    assert not np.any(base & ~mask)
                if b=="A":
                    previous_masks[method]=mask
                a_mask=previous_masks[method]
                compared = a_mask is not None and mask is not None
                row=dict(branch=b,method=method,frame_uid=p["frame_uid"],frame_id=i,source_step=step,
                    sim_s=p["source_time_s"],delivery_step=p["delivery_step"],phase=p["phase"],
                    scheduled=p["scheduled"],extra_scheduled=p["extra_scheduled"],detector_status=p["status"],
                    confidence=p["confidence"],new_anchor=p["accepted_detector_anchor"],anchor_frame_id=p["anchor_frame_id"],
                    anchor_age_s=p["anchor_age_s"],tracker_valid=v["tracker_valid"],m3_update=v["m3_update"],
                    q1=v["q1_state"],q2=v["q2_state"],q2_reason=v["q2_reason"],available=v["available_for_use"],
                    evidence_kind=v["evidence_kind"],evidence_frame_id=v["evidence_frame_id"],
                    evidence_source_time_s=v["evidence_source_time_s"],visual_age_at_exposure_s=v["visual_observation_age_s"],
                    mask_present=mask is not None, published_usable_mask=bool(v["available_for_use"]),
                    consumed_usable_mask=bool(v["available_for_use"]),simulated_result_message_consumed=True,
                    replay_publish_ns=p["replay_result_publish_ns"],replay_receive_ns=p["replay_receive_ns"],
                    replay_consume_end_ns=p["replay_consume_end_ns"],gt_px=int(gt.sum()),
                    m0_iou=biou,iou=iou,tp=tp,fp=fp,fn=fn,
                    m3_added_tp=tp-btp if btp is not None and tp is not None else None,
                    m3_added_fp=fp-bfp if bfp is not None and fp is not None else None,
                    false_pixels_added_vs_A=int(np.count_nonzero(mask & ~a_mask & ~gt)) if compared else
                    (fp if a_mask is None and mask is not None else 0),
                    newly_covered_true_pixels_vs_A=int(np.count_nonzero(mask & ~a_mask & gt)) if compared else
                    (tp if a_mask is None and mask is not None else 0),
                    contact=phys.get(step,("",None))[0],tactile_sample_id=touch["sample_id"] if touch else None,
                    tactile_asof="archived_exposure_start_monotonic_ns",decision_sample_id=decision_touch["sample_id"] if decision_touch else None,
                    tactile_valid=touch is not None,tactile_nonzero=bool(touch and touch["response_class"]=="valid_nonzero"),
                    tactile_left=touch["left"] if touch else None,tactile_right=touch["right"] if touch else None)
                assert not row["available"] or (row["q1"]==row["q2"]=="VALID" and row["evidence_frame_id"]==i)
                table.append(row)
                by_branch[b,method,i]=row
    csv_file(output / "results/paired_exposure_evaluation.csv",table)
    csv_file(output / "results/contact13.csv",[r for r in table if r["contact"]])
    csv_file(output / "results/key32.csv",[r for r in table if r["frame_id"]>=len(frames)-32])
    csv_file(output / "results/terminal_hold_entry_to_end33.csv",[r for r in table if r["frame_id"]>=len(frames)-33])
    csv_file(output / "results/exposure_cost.csv",costs)
    exposure_steps = [f["delivery_step"] for f in frames]
    # Every offered result replaces the previous result, including unusable results.
    # Score after the result on its source boundary, as in the native same-step consumer.
    aligned=[]
    available_ms=Counter()
    for step,(packet,wall,t) in real_decisions.items():
        i=bisect_right(exposure_steps,step)-1
        if i<0: continue
        dt = .002 if step+1 in phys else 0.
        assert phys.get(step,(None,t))[1] == t or abs(phys.get(step,(None,t))[1]-t)<1e-10
        for b in ("A","B"):
            for method in ("V1","V2"):
                r=by_branch[b,method,i]
                vage=(step-r["source_step"])*.002
                fresh=bool(r["evidence_frame_id"]==i and 0<=vage<=.200)
                valid=bool(fresh and r["available"])
                if valid:
                    available_ms[b,method] += max(0,min(.200-vage,dt))*1000
                eligible_touch=bool(packet and packet["response_class"]=="valid_nonzero")
                if b=="A" and (valid and eligible_touch)!=(method in archived_candidate[step]):
                    archived_usage_disagreements[method] += 1
                if not eligible_touch:
                    continue
                tage=(step-packet["source_step"])*.002
                assert 0<=tage<=.040
                current = bool(fresh and r["mask_present"])
                gates=bool(current and r["q1"]==r["q2"]=="VALID" and valid)
                scored=bool(current and r["iou"] is not None and r["iou"]>=.50)
                qual=bool(gates and scored and r["contact"] and phys[step][0])
                end=round(t+max(0,min(dt,.200-vage,.040-tage)),9)
                aligned.append(dict(branch=b,method=method,decision_step=step,decision_sim_s=t,
                    original_decision_monotonic_ns=wall,frame_id=i,source_step=r["source_step"],delivery_step=r["delivery_step"],
                    sim_visual_age_s=vage,tactile_id=packet["sample_id"],tactile_source_step=packet["source_step"],
                    tactile_delivery_step=packet["delivery_step"],sim_tactile_age_s=tage,
                    current_mask_and_nonzero=current,gate_allowed_and_nonzero=gates,
                    public_candidate_and_nonzero=gates,archived_public_candidate=method in archived_candidate[step],current_iou_pass_and_nonzero=scored,
                    qualified=qual,interval_end_s=end,contact_at_exposure=r["contact"],contact_at_decision=phys[step][0]))
    csv_file(output / "tactile_alignment/contact_decisions.csv",aligned)
    info = dict(physical_source_groups=1, physical_exposures=len(frames), total_physical_decisions=len(real_decisions),
                delivered_tactile=len(packets),valid_nonzero_tactile=sum(p["response_class"]=="valid_nonzero" for p in packets.values()),
                archived_public_candidate_decisions_by_method={m:sum(m in v for v in archived_candidate.values()) for m in ("V1","V2")},
                A_archived_public_candidate_disagreements={m:archived_usage_disagreements[m] for m in ("V1","V2")},
                branches={},methods={},boundary_interval="Decision to next physical boundary, truncated at either observation expiry and terminal boundary; shared sim-step counterfactual, not online wall delivery.")
    for b in ("A","B"):
        cc=[c for c in costs if c["branch"]==b]
        info["branches"][b]=dict(calls=sum(c["scheduled"] for c in cc),additional_yolo=sum(c["extra_scheduled"] for c in cc),
                anchors=sum(p["accepted_detector_anchor"] for p in preds[b]),
                extra_anchor_fids=[p["frame_id"] for p in preds[b] if p["extra_scheduled"] and p["accepted_detector_anchor"]],
                extra_miss_fids=[p["frame_id"] for p in preds[b] if p["extra_scheduled"] and not p["accepted_detector_anchor"]],
                trigger_frames=[dict(frame_id=c["frame_id"],additional_call_ms=c["extra_inference_ms"],
                  historical_capture_to_consume_ms=c["archive_capture_to_consume_ms"],
                  same_frame_offline_read_to_consume_ms=c["offline_read_to_consume_ms"])
                  for c in cc if c["extra_scheduled"]],
                extra_anchor_candidates=sum((p["model_output_counts"] or {}).get("boxes_after_threshold_and_nms",0)
                                           for p in preds[b] if p["extra_scheduled"]),
                archived_yolo=quant([c["archive_detector_ms"] for c in cc if c["archive_detector_ms"] is not None]),
                actual_extra_yolo=quant([c["extra_inference_ms"] for c in cc if c["extra_scheduled"]]),
                accounted_yolo=quant([c["accounted_detector_ms"] for c in cc if c["scheduled"]]),
                archived_capture_to_consume=quant([c["archive_capture_to_consume_ms"] for c in cc]),
                modeled_capture_to_consume=quant([c["additive_capture_to_consume_estimate_ms"] for c in cc]),
                measured_offline_read_to_consume=quant([c["offline_read_to_consume_ms"] for c in cc]),
                archived_over_15hz=sum(c["archive_capture_to_consume_ms"]>1000/15 for c in cc),
                offline_over_15hz=sum(c["offline_read_to_consume_ms"]>1000/15 for c in cc))
        for method in ("V1","V2"):
            rows=[r for r in table if r["branch"]==b and r["method"]==method]
            contact_rows=[r for r in rows if r["contact"]]
            events=[r for r in rows if r["extra_scheduled"] and r["new_anchor"]]
            nexts=[]
            for a in events:
                track=[r for r in rows[a["frame_id"]+1:] if r["anchor_frame_id"]==a["frame_id"]]
                old=next((r for r in reversed(rows[:a["frame_id"]]) if r["new_anchor"]),None)
                nexts.append(dict(extra_anchor_frame=a["frame_id"],extra_anchor_s=a["sim_s"],
                      anchor_q1=a["q1"],anchor_q2=a["q2"],anchor_usable=a["available"],anchor_iou=a["iou"],
                      previous_anchor_frame=old["frame_id"] if old else None,
                      previous_anchor_interval_s=a["sim_s"]-old["sim_s"] if old else None,
                      first_tracker=next((r["frame_id"] for r in track if r["tracker_valid"] and r["evidence_frame_id"]==r["frame_id"]),None),
                      first_m3=next((r["frame_id"] for r in track if r["m3_update"]),None),
                      first_valid_q1_q2=next((r["frame_id"] for r in track if r["available"]),None),
                      available_during_contact_from_this_anchor=sum(bool(r["available"] and r["contact"]) for r in track)))
            times=[r for r in aligned if r["branch"]==b and r["method"]==method]
            filters={}
            for key in ("current_mask_and_nonzero","public_candidate_and_nonzero","gate_allowed_and_nonzero","current_iou_pass_and_nonzero","qualified"):
                passed=[x for x in times if x[key]]
                fids=sorted({x["frame_id"] for x in passed})
                bands=[]
                for x in passed:
                    t=x["decision_sim_s"]; end=x["interval_end_s"]
                    if bands and abs(bands[-1][1]-t)<1e-9:
                        bands[-1][1]=end
                    else: bands.append([t,end])
                filters[key]=dict(unique_exposures=len(fids),unique_tactile=len({x["tactile_id"] for x in passed}),
                    decision_count=len(passed),first_to_last_exposure_span_s=round(rows[fids[-1]]["sim_s"]-rows[fids[0]]["sim_s"],9) if fids else None,
                    longest_s=round(max((end-start for start,end in bands),default=0),9),
                    total_s=round(sum(end-start for start,end in bands),9))
            info["methods"][b+"_"+method]=dict(contact_exposures=len(contact_rows),contact_q2=dict(Counter(r["q2"] for r in contact_rows)),
                contact_q1=dict(Counter(r["q1"] for r in contact_rows)),contact_usable=sum(r["available"] for r in contact_rows),
                contact_iou_qualified=sum(r["iou"] is not None and r["iou"]>=.50 for r in contact_rows),
                contact_iou_median=(float(np.median([r["iou"] for r in contact_rows if r["iou"] is not None]))
                                    if any(r["iou"] is not None for r in contact_rows) else None),
                contact_m3_added_fp=sum(r["m3_added_fp"] or 0 for r in contact_rows),
                contact_false_added_vs_A=sum(r["false_pixels_added_vs_A"] for r in contact_rows),
                all_false_added_vs_A=sum(r["false_pixels_added_vs_A"] for r in rows),available_total=sum(r["available"] for r in rows),
                usable_vision_hold_s=round(available_ms[b,method]/1000,9),extra_anchor_followup=nexts,nonzero_touch_pairs=filters)
    save(output / "results/paired_summary.json",info)


if __name__=="__main__":
    parser=argparse.ArgumentParser(description=__doc__)
    for arg in ("root","parent","seal"): parser.add_argument("--"+arg,type=Path,required=True)
    parser.add_argument("--output",type=Path)
    a=parser.parse_args()
    out=a.output or a.root
    for name in ("results","tactile_alignment"): (out/name).mkdir(parents=True,exist_ok=True)
    score_all(a.root,a.parent,a.seal,out)

