"""Independent outcome cross-check after the observation-only quality seal.

Recomputes visible-mask IoU and 10 ms asynchronously aligned intervals using
the unchanged TRACK-01 sources. It does not run the new quality algorithms.
"""
import argparse
from collections import Counter
import csv
from itertools import groupby
from pathlib import Path
import math
import json

import numpy as np

from independent_archive_audit import ARCHIVE, checked_path, digest, read, read_rows, require

STAGES = {"Q0": "q0_state", "Q-age": "q_age_state", "Q1": "q1_state", "Q-all-reject": "all_reject_state"}
METHODS = {"V1", "V2"}
DT = .002
AGE_STEPS = 100
TRIALS = ("view_contact_01","view_a_01","view_clip_01")


def csv_read(path):
    with path.open(newline="", encoding="utf-8") as f:
        return list(csv.DictReader(f))


def parse_int(value):
    return None if value in (None, "") else int(value)


def parse_bool(value):
    require(value in [True, False, "True","False"], "Invalid bool in original ledger")
    return value in (True, "True")


def group_id(row):
    return row["trial"],row["method"],int(row["frame_id"])


def seconds(ticks):
    return round(ticks * DT, 9)


def keydict(rows0, key):
    result = {}
    for row in rows0:
        k = key(row)
        require(k not in result, f"Duplicate outcome: {k}")
        result[k] = row
    return result


def gate_classify(state, reliable):
    if state == "VALID":
        return "usable_accepted" if reliable else "false_accept"
    if state == "REJECTED":
        return "false_reject" if reliable else "correct_reject"
    require(state == "UNCERTAIN", f"Unknown state: {state}")
    return "usable_uncertain" if reliable else "bad_uncertain"


def only_after_seal(root):
    path = root/"audit"/"online_decision_seal.json"
    require(path.is_file(), "Post-seal verification must wait for the final observation receipt")
    seal = read(path)
    require(seal["supervision_loaded"] is False and seal["all_writers_exited"] is True, "Missing isolation receipt")
    require(digest(root/"configs/quality_protocol.json") == seal["config_sha256"], "Protocol changed")
    require("results/quality_decisions.jsonl" in seal["files_sha256"], "Missing gate states in ledger")
    for rel, recorded in seal["files_sha256"].items():
        require(digest(checked_path(root, rel)) == recorded, f"Sealed decision artifact changed: {rel}")
    return read_rows(root/"results/quality_decisions.jsonl"), digest(path), seal["files_sha256"]


def require_mask(root, rel, inventory):
    path = checked_path(root, rel)
    require(digest(path) == inventory[rel], f"Mask differs from source SHA: {rel}")
    mask = np.load(path, allow_pickle=False)
    require(mask.dtype == np.bool_ and mask.shape == (489,653), "Mask raster/calibration shape changed")
    return mask


def groups_after_seal(result_root, track_root, evaluation_root):
    online_rows, online_seal_sha, online_hashes = only_after_seal(result_root)
    verified_online = keydict(online_rows, group_id)
    require(len(verified_online) == 616, "Wrong number of original tracking frames in quality input")
    old_plan = read(track_root/"configs/tracking_experiments.json")
    old_mask_seal = read(track_root/"audit/prediction_seal.json")
    require(old_mask_seal["all_prediction_writers_exited"] is True and old_mask_seal["pre_evaluation"] is True,
            "Original track output not sealed")
    lineage = read(track_root/"evaluation/evaluation_input_lineage.json")
    truth_root = Path(lineage["source_vt_version"]).resolve(strict=True)
    published_scores = keydict((r for r in csv_read(track_root/"evaluation/frame_metrics.csv")
                                if r["method"] in METHODS), group_id)
    official_quality = keydict(csv_read(evaluation_root/"frame_metrics.csv"),
                               lambda r: (*group_id(r), r["policy"]))
    require(set(verified_online) == set(published_scores) and len(official_quality) == 2464,
            "Exposure membership or policy count differs")
    group_per_trial = {r["trial"]: r["source_group"] for r in old_plan["trials"]}
    require(len(set(group_per_trial.values())) == 3, "Different trial name with duplicate physical identity")
    original_pred = {}
    for trial in TRIALS:
        for r in read_rows(track_root/"predictions"/f"{trial}.jsonl"):
            if r["method"] in METHODS:
                original_pred[group_id(r)] = r
    require(set(original_pred) == set(verified_online), "Track evidence membership changed")
    counts = {}
    quality_by_time = {}
    ground = {}
    any_pending = {}
    last_active = {}
    for k in sorted(verified_online):
        trial, method, fid = k
        data = verified_online[k]
        pred = original_pred[k]
        base = published_scores[k]
        require(data["source_group"] == group_per_trial[trial], "Wrong assigned physical group")
        exact = ("prediction_mask","source_step","delivery_step","evidence_source_step","evidence_delivery_step",
                 "last_detector_success_time","detector_valid","tracker_valid","is_new_observation")
        require(all(data[x] == pred[x] for x in exact), f"Gate rewrote original input on {k}")
        require(data["q0_state"] == ("VALID" if pred["visual_valid"] else "REJECTED"), f"Q0 differs on {k}")
        if any_pending.get((trial,method),False) and data["q1_state"] == "VALID":
            require(pred["evidence_kind"] == "detector" and pred["detector_valid"], "Release without legitimate detector")
        any_pending[(trial,method)] = data["pending_reacquire"]
        if data.get("features",{}).get("reveal_active_edges"):
            last_active.setdefault((trial,method),[]).append(fid)
        if base["gt_visible_mask"] not in ground:
            ground[base["gt_visible_mask"]] = require_mask(truth_root,base["gt_visible_mask"],lineage["validated_archived_inputs"])
        gt = ground[base["gt_visible_mask"]]
        mask = require_mask(track_root,pred["prediction_mask"],old_mask_seal["files_sha256"])
        union = int((gt | mask).sum())
        require(union>0,"No defined IoU reference")
        iou = int((gt & mask).sum()) / union
        require(math.isclose(iou,float(base["mask_iou"]),rel_tol=0.,abs_tol=1e-10),"Original diagnostic IoU changed")
        ok = iou >= .50
        is_contact = parse_bool(base["source_physical_contact"])
        dur = round(float(base["sample_to_next_sample_s"]) / DT)
        for label, field in STAGES.items():
            state = data[field]
            accepted = state == "VALID"
            metric = official_quality[trial,method,fid,label]
            error = gate_classify(state,ok)
            require(error == metric["error_kind"] and math.isclose(iou,float(metric["mask_iou"]),abs_tol=1e-10),
                    f"Evaluator scored a different quality state for {k,label}")
            meter = counts.setdefault((trial,method,label),Counter())
            meter["all_regular"] += 1
            meter["contact_regular"] += is_contact
            meter["contact_usable"] += is_contact and ok
            meter["contact_usable_accepted"] += is_contact and ok and accepted
            meter[error] += 1
            meter[error+"_ticks"] += dur
            quality_by_time[(trial,method,fid,label)] = (state,ok,is_contact)
        out = data.get("outside_support_mask")
        if out:
            support = require_mask(result_root,out,online_hashes)
            require(not np.any(support & mask), "Exterior support leaked inside the frozen prediction")
    decision_tally = {}
    for row in csv_read(track_root/"evaluation/decision_timeline.csv"):
        if row["method"] not in METHODS or not parse_bool(row["tactile_nonzero"]):
            continue
        step = int(row["decision_step"])
        frame = parse_int(row["latest_frame_id"])
        if frame is None:
            continue
        src = parse_int(row["latest_regular_source_step"])
        dst = parse_int(row["latest_regular_delivery_step"])
        ts = parse_int(row["tactile_source_step"])
        td = parse_int(row["tactile_delivery_step"])
        require(src <= dst <= step and ts <= td <= step and step-ts <=20, "Future or overly old baseline input")
        previous = original_pred[row["trial"],row["method"],frame]
        evidence_step = previous["evidence_source_step"]
        anchor = (round(previous["last_detector_success_time"] / DT)
                  if previous["last_detector_success_time"] is not None else None)
        eligible = parse_bool(row["tracker_current_valid"]) and step-evidence_step <= AGE_STEPS
        for label in STAGES:
            state, ok, contact_acquired = quality_by_time[row["trial"],row["method"],frame,label]
            q = decision_tally.setdefault((row["trial"],row["method"],label),
                                          {"sim_steps":0, "acquired_contact_frame_ids":set(),"decision_s":None})
            admitted = eligible and state == "VALID"
            if label=="Q-age" and admitted:
                admitted = anchor is not None and step-anchor <= AGE_STEPS
            if admitted and ok and contact_acquired:
                q["sim_steps"] += round(float(row["decision_interval_s"])/DT)
                q["acquired_contact_frame_ids"].add(frame)
    official_trial_summary = keydict(
        (r for r in csv_read(evaluation_root/"trial_summary.csv") if r["scope"]=="all_regular"),
        lambda r: (r["trial"],r["method"],r["policy"]))
    official_timing = keydict(
        (r for r in csv_read(evaluation_root/"contact_overlap_summary.csv")
         if r["scope"]=="gate_scored_contact_acquired_nonzero_overlap"),
        lambda r: (r["trial"],r["method"],r["policy"]))
    full = []
    for key, values in sorted(counts.items()):
        trial, method, policy = key
        item = {"trial":trial,"source_group":group_per_trial[trial],"method":method,"policy":policy}
        for name, value in values.items():
            item[name[:-6]+"_exposure_s" if name.endswith("_ticks") else name] = (
                seconds(value) if name.endswith("_ticks") else value)
        syn = decision_tally.get(key)
        item.update({"scored_contact_overlap_s":seconds(syn["sim_steps"]) if syn else 0,
                     "distinct_scored_contact_overlap_frames":len(syn["acquired_contact_frame_ids"]) if syn else 0})
        independent_counts = ("usable_accepted","false_accept","correct_reject",
                              "false_reject","usable_uncertain","bad_uncertain")
        official = official_trial_summary[key]
        require(int(official["method_exposure_rows"]) == values["all_regular"], f"Wrong denominator {key}")
        for kind in independent_counts:
            require(int(official[kind]) == values[kind], f"Different official tally {key,kind}")
            sec = official.get(kind+"_s")
            if sec not in ("", None):
                require(math.isclose(float(sec),seconds(values[kind+"_ticks"]),abs_tol=1e-9),
                        f"Different official exposure duration {key,kind}")
        reference = official_timing[key]
        require(math.isclose(float(reference["duration_s"]),item["scored_contact_overlap_s"],abs_tol=1e-9)
                and int(reference["unique_regular_exposures"]) == item["distinct_scored_contact_overlap_frames"],
                f"Different official contact overlap {key}")
        full.append(item)
    return {"status":"independent cross-check passed", "official_quality_frame_rows_verified":len(official_quality),
            "evaluation_root":str(evaluation_root),
            "regular_exposures":308,"physical_source_groups":3,"untouched_independent_test_groups":0,
            "verified_online_output_seal_sha256":online_seal_sha, "archived_track_files_unchanged":True,
            "new_steps":0,"new_yolo_calls":0,"additional_hardware_operations":0,"audited":full,
            "admitted_risk_warning_frames":{trial+":"+method: ids for (trial,method),ids in sorted(last_active.items())},
            "timing_scope":"original nominal 100 Hz replay receipt; no measured online handoff"}


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--quality-root",type=Path,required=True)
    parser.add_argument("--track-root",type=Path,default=ARCHIVE)
    parser.add_argument("--evaluation-root",type=Path)
    parser.add_argument("--output",type=Path,required=True)
    a = parser.parse_args()
    result_root = a.quality_root.resolve(strict=True)
    eval_root = (a.evaluation_root or result_root/"evaluation").resolve(strict=True)
    outcome = groups_after_seal(result_root,a.track_root.resolve(strict=True),eval_root)
    with a.output.open("x",encoding="utf-8") as f:
        json.dump(outcome,f,ensure_ascii=False,indent=2,allow_nan=False)
        f.write("\n")
