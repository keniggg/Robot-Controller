"""Isolated post-seal evaluation of the four fixed visual coverage policies."""
import argparse
from collections import Counter, defaultdict
import csv
from decimal import Decimal
import hashlib
import json
import math
from pathlib import Path

import numpy as np

VERSIONS = Path("/home/zhuyupei/ssd_data/大论文/E01_P0-P3_20261116/versions")
TRACK = VERSIONS / "SIM-VT-TRACK-01_20261119T072254Z_4f4936"
VT = VERSIONS / "SIM-E03-B-VT-01_20261119T024013Z_06829a"
TRIALS = ("view_contact_01", "view_a_01", "view_clip_01")
METHODS = ("V1", "V2")
POLICIES = {"Q0": "q0_state", "Q-age": "q_age_state", "Q1": "q1_state",
            "Q-all-reject": "all_reject_state"}
STATES = {"VALID", "UNCERTAIN", "REJECTED"}
DT = Decimal(".002")
IOU_MIN = .50
AGE_LIMIT_STEPS = 100
TACTILE_LIMIT_STEPS = 20


def need(test, msg):
    if not test:
        raise RuntimeError(msg)


def digest(path):
    h = hashlib.sha256()
    with Path(path).open("rb") as stream:
        for b in iter(lambda: stream.read(1024 * 1024), b""):
            h.update(b)
    return h.hexdigest()


def read(path):
    return json.loads(Path(path).read_text(encoding="utf-8"))


def rows(path):
    with Path(path).open(encoding="utf-8") as stream:
        return [json.loads(line) for line in stream if line.strip()]


def csv_rows(path):
    with Path(path).open(encoding="utf-8", newline="") as stream:
        return list(csv.DictReader(stream))


def as_bool(value):
    need(value in ("True", "False"), "Unexpected baseline boolean " + str(value))
    return value == "True"


def optional_int(v):
    return int(v) if v not in (None, "") else None


def optional_float(v):
    if v in (None, ""):
        return None
    f = float(v)
    need(math.isfinite(f), "Expected finite value")
    return f


def seconds(step):
    return float(DT * step) if step is not None else None


def ticks(seconds0):
    t = Decimal(str(seconds0)) / DT
    s = int(round(t))
    need(abs(t - s) <= Decimal(".00001"), "Float time is not supported by the frozen 2ms clock")
    return s


def dump(path, data):
    with path.open("x", encoding="utf-8") as stream:
        json.dump(data, stream, ensure_ascii=False, allow_nan=False, indent=2)
        stream.write("\n")


def write_csv(path, records, columns=None):
    headers = columns or list(dict.fromkeys(k for row in records for k in row))
    need(headers, "CSV schema unavailable")
    with path.open("x", newline="", encoding="utf-8") as stream:
        writer = csv.DictWriter(stream, fieldnames=headers)
        writer.writeheader()
        writer.writerows(records)


class Verified:
    def __init__(self, root, hashes):
        self.root = root.resolve(strict=True)
        self.hashes = hashes
        self.checked = {}

    @classmethod
    def archive(cls, root):
        sums = root / "SHA256SUMS"
        h = dict(l.split("  ", 1)[::-1] for l in sums.read_text(encoding="utf-8").splitlines() if l)
        return cls(root, h)

    def file(self, relative, prefix=None):
        p = Path(relative)
        need(not p.is_absolute() and ".." not in p.parts, "Unsafe relative path " + relative)
        if prefix:
            need(relative.startswith(prefix), "Unexpected asset class " + relative)
        path = (self.root / p).resolve(strict=True)
        need(self.root in path.parents, "Asset escaped root " + relative)
        if relative not in self.checked:
            h = digest(path)
            need(h == self.hashes.get(relative), "Unbound/mismatched hash " + str(path))
            self.checked[relative] = h
        return path


def bind_online(root, config_rel):
    # No prior evaluation source is loaded until this function has verified the
    # fresh gate output and its claimed online/evaluation separation.
    s = root / "audit/online_decision_seal.json"
    raw = read(s)
    need(raw["supervision_loaded"] is False and raw["all_writers_exited"] is True and raw["pre_evaluation"] is True,
         "A closed observation-only output ledger is required before scoring")
    need(raw["n_original_exposures"] == 308 and raw["output_rows"] == 616 and
         raw["new_mj_steps"] == raw["new_yolo_calls"] == 0, "Frozen replay scope changed")
    need(raw["preselection_sha256"]==digest(root/"audit/online_preselection.json"),
         "Preselection seal changed")
    need(raw["source_prediction_seal_sha256"]==digest(TRACK/"audit/prediction_seal.json"),
         "Source prediction seal changed")
    store = Verified(root, raw["files_sha256"])
    config = root / config_rel
    need(config.resolve(strict=True).parent == (root / "configs").resolve(strict=True),
         "The pre-run quality configuration must reside inside the release")
    need(digest(config) == raw["config_sha256"], "Quality configuration digest differs")
    decision_path = store.file("results/quality_decisions.jsonl", "results/")
    for name in raw["files_sha256"]:
        store.file(name)
    return raw, store, rows(decision_path)


def frame_key(r):
    return r["trial"], r["method"], int(r["frame_id"])


def unique_index(items, key, purpose):
    out = {}
    for row in items:
        k = key(row)
        need(k not in out, "Duplicate " + purpose + " " + str(k))
        out[k] = row
    return out


def read_mask(store, path, prefix, shape=None):
    if not path:
        return None
    mask = np.load(store.file(path, prefix), allow_pickle=False)
    need(mask.ndim == 2 and mask.dtype == np.bool_ and (shape is None or mask.shape == shape),
         "Unexpected mask shape or type")
    return mask


def measure_iou(mask, gt):
    if mask is None:
        return None
    union = (mask | gt).sum()
    return float((mask & gt).sum() / union) if union else None


def classify(usable, state):
    if usable is None:
        return "unscored"
    if state == "VALID":
        return "usable_accepted" if usable else "false_accept"
    if state == "UNCERTAIN":
        return "usable_uncertain" if usable else "bad_uncertain"
    return "false_reject" if usable else "correct_reject"


def fields_for_plot(o):
    f = o.get("features") or {}
    props = {name: o.get(name) for name in (
        "q0_state", "q_age_state", "q1_state", "q1_reason", "q_age_reason",
        "all_reject_state", "pending_reacquire", "outside_support_mask", "reacquire_stage",
        "last_detector_anchor_frame", "last_detector_anchor_age_s", "last_detector_anchor_delivery_step")}
    for k in ("outside_support_pixels", "old_outside_support_pixels", "mask_area_px", "previous_mask_area_px",
              "expected_area_from_local_scale_px", "historical_edge_touch", "reveal_active_edges",
              "candidate_gaps", "independent_support_px_by_edge", "pose_inward_median_px_by_edge",
              "border_margins_px", "prior_frustum_support_px_by_edge", "current_edge_touch",
              "local_area_model_unexplained_px", "offmask_support_fraction_of_track_area",
              "previous_regular_frame_id"):
        v = f.get(k)
        props[k] = json.dumps(v, ensure_ascii=False, sort_keys=True) if isinstance(v, (dict, list)) else v
    for edge in ("left", "right", "top", "bottom"):
        props["border_" + edge + "_px"] = (f.get("border_margins_px") or {}).get(edge)
        props["pose_inward_" + edge + "_median_px"] = (f.get("pose_inward_median_px_by_edge") or {}).get(edge)
        props["independent_support_" + edge + "_px"] = (f.get("independent_support_px_by_edge") or {}).get(edge)
    return props


def frame_metrics(online, track, vt, sealed_store):
    official = csv_rows(track.file("evaluation/frame_metrics.csv"))
    references = unique_index((r for r in official if r["method"] in METHODS), frame_key, "original score")
    by_frame = unique_index(online, frame_key, "online exposure")
    need(set(references) == set(by_frame), "Online sample membership differs from original regular V1/V2 ledger")
    archive_cfg = read(track.file("configs/tracking_experiments.json"))
    groups = {x["trial"]: x["source_group"] for x in archive_cfg["trials"]}
    need(set(groups) == set(TRIALS) and len(set(groups.values())) == 3, "Source group registry changed")
    pred_seal = read(track.file("audit/prediction_seal.json"))
    need(pred_seal["pre_evaluation"] and pred_seal["all_prediction_writers_exited"],
         "Sealed TRACK-01 prediction source required")
    output = []
    preceding = {}
    for key in sorted(references, key=lambda t:(TRIALS.index(t[0]), METHODS.index(t[1]), t[2])):
        b, o = references[key], by_frame[key]
        trial, method, fid = key
        need(o["source_group"] == groups[trial], "Source-group identity changed")
        step, dst = o["source_step"], o["delivery_step"]
        need(step == int(b["source_step"]) and dst == int(b["delivery_step"]) and
             0 <= step <= dst and ticks(o["source_time_s"]) == step and
             ticks(o["delivery_time_s"]) == dst, "Exposure clock or assignment changed")
        source = o["evidence_source_step"]
        delivery = o["evidence_delivery_step"]
        need(source == optional_int(b["evidence_source_step"]) and delivery == optional_int(b["evidence_delivery_step"])
             and (source is None or source <= delivery <= dst),
             "Quality gate mutated evidence timestamps or read future evidence")
        anchor = optional_float(b["last_detector_success_time"])
        actual_anchor = optional_float(o["last_detector_success_time"])
        need((anchor is None and actual_anchor is None) or (anchor is not None and actual_anchor is not None
             and ticks(anchor) == ticks(actual_anchor)), "Frozen detector anchor time changed")
        need(o["detector_valid"] == as_bool(b["detector_valid"]) and
             o["tracker_valid"] == as_bool(b["tracker_valid"]) and
             o["is_new_observation"] == as_bool(b["is_new_observation"]),
             "Eligibility flag changed")
        need((o["prediction_mask"] or "") == b["prediction_mask"], "Gate altered tracker masks")
        need((o["q0_state"] == "VALID") == as_bool(b["visual_valid"]),
             "Q0 differs from the frozen operating decision")
        need(o["all_reject_state"] == "REJECTED", "Degenerate reference is not always withholding")
        for p in POLICIES.values():
            need(o[p] in STATES and (o[p] != "VALID" or o["q0_state"] == "VALID"), "Invalid or promoted quality state")
        was_pending = preceding.get((trial, method), False)
        if was_pending and o["q1_state"] == "VALID":
            need(o["detector_valid"], "Q1 recovered while pending without original accepted detector")
        preceding[trial, method] = bool(o["pending_reacquire"])
        if o["q_age_state"] == "VALID":
            need(actual_anchor is not None and dst - ticks(actual_anchor) <= AGE_LIMIT_STEPS and
                 source is not None and dst - source <= AGE_LIMIT_STEPS, "Q-age passed expired evidence")
        gt = read_mask(vt, b["gt_visible_mask"], "datasets/supervision/")
        need(int(gt.sum()) == int(b["gt_visible_px"]), "Independent visible mask support differs from Track-01")
        mask = read_mask(track, o["prediction_mask"], "predictions/", gt.shape)
        if mask is not None:
            need(track.checked[o["prediction_mask"]] == pred_seal["files_sha256"][o["prediction_mask"]],
                 "Mask does not match original pre-evaluation seal")
        iou = measure_iou(mask, gt)
        archived = optional_float(b["mask_iou"])
        need((iou is None and archived is None) or (iou is not None and archived is not None
             and abs(iou - archived) < 1e-10), "Frozen evaluation IoU no longer reproducible")
        candidate = read_mask(sealed_store, o.get("outside_support_mask"), "results/", gt.shape)
        if candidate is not None and mask is not None:
            need(not (candidate & mask).any(), "Declared independent exterior support overlaps frozen mask")
        candidate_n = int(candidate.sum()) if candidate is not None else None
        candidate_good = int((candidate & gt).sum()) if candidate is not None else None
        expected_outside=(o.get("features") or {}).get("outside_support_pixels")
        need((candidate_n or 0)==expected_outside,"Exterior support mask and reported pixel count disagree")
        gt_missed = int((gt & ~mask).sum()) if mask is not None else None
        usable = None if iou is None else iou >= IOU_MIN
        duration = ticks(b["sample_to_next_sample_s"])
        need(duration >= 0, "Negative reference frame duration")
        common = {
            **b, **fields_for_plot(o), "trial":trial, "method":method, "frame_id":fid,
            "source_group":groups[trial], "source_step":step, "source_time_s":seconds(step),
            "delivery_step":dst, "delivery_time_s":seconds(dst), "mask_iou":iou,
            "is_usable_iou":usable, "is_archive_tracker_update":as_bool(b["is_new_tracker_update"]),
            "is_contact_exposure":as_bool(b["source_physical_contact"]),
            "elapsed_ticks":duration, "elapsed_s":seconds(duration),
            "pred_mask_area_px":int(mask.sum()) if mask is not None else None,
            "visible_undercoverage_px":gt_missed, "offline_candidate_support_px":candidate_n,
            "offline_candidate_inside_visible_target_px":candidate_good,
            "offline_exterior_support_precision":candidate_good/candidate_n if candidate_n else None,
            "offline_exterior_support_recall_of_missing":candidate_good/gt_missed
                if candidate_good is not None and gt_missed else None,
        }
        for policy, prop in POLICIES.items():
            state = o[prop]
            output.append({
                **common, "policy":policy, "state":state, "is_accepted":state=="VALID",
                "error_kind":classify(usable, state),
                "reason":o.get("q1_reason") if policy=="Q1" else o.get("q_age_reason") if policy=="Q-age" else
                         b["visual_reject_reason"] if policy=="Q0" else "always_withhold_reference",
            })
    need(len(output) == 308 * 2 * 4, "Not all original regular exposures were evaluated")
    return output, groups


def frac(n, d):
    return n/d if d else None


def summary(data, scope, trial, method, policy):
    kinds = Counter(r["error_kind"] for r in data)
    times = Counter()
    for r in data:
        times[r["error_kind"]] += r["elapsed_ticks"]
    states = Counter(r["state"] for r in data)
    accepted_scorable = kinds["usable_accepted"] + kinds["false_accept"]
    usable = kinds["usable_accepted"] + kinds["false_reject"] + kinds["usable_uncertain"]
    bad = kinds["false_accept"] + kinds["correct_reject"] + kinds["bad_uncertain"]
    return {
        "scope":scope, "trial":trial, "method":method, "policy":policy,
        "independent_source_groups":len({r["source_group"] for r in data}),
        "distinct_trial_exposure_ids":len({(r["trial"],r["frame_id"]) for r in data}),
        "method_exposure_rows":len(data), "scored_exposures":usable+bad, "unknown_iou_exposures":kinds["unscored"],
        "usable_exposures":usable, "unreliable_exposures":bad, "accepted_count":states["VALID"],
        "uncertain_count":states["UNCERTAIN"], "rejected_count":states["REJECTED"],
        "accepted_scored_count":accepted_scorable, "usable_accepted":kinds["usable_accepted"],
        "false_accept":kinds["false_accept"], "correct_reject":kinds["correct_reject"],
        "false_reject":kinds["false_reject"], "usable_uncertain":kinds["usable_uncertain"],
        "bad_uncertain":kinds["bad_uncertain"],
        "usable_withheld_total":kinds["false_reject"]+kinds["usable_uncertain"],
        "bad_withheld_total":kinds["correct_reject"]+kinds["bad_uncertain"],
        "acceptance_coverage":frac(states["VALID"],len(data)),
        "usable_retained_fraction":frac(kinds["usable_accepted"], usable),
        "risk_given_accepted":frac(kinds["false_accept"], accepted_scorable),
        "correct_reject_s":seconds(times["correct_reject"]), "false_reject_s":seconds(times["false_reject"]),
        "false_accept_s":seconds(times["false_accept"]),
        "usable_uncertain_s":seconds(times["usable_uncertain"]), "bad_uncertain_s":seconds(times["bad_uncertain"]),
        "usable_accepted_s":seconds(times["usable_accepted"]),
        "usable_withheld_total_s":seconds(times["false_reject"]+times["usable_uncertain"]),
        "bad_withheld_total_s":seconds(times["correct_reject"]+times["bad_uncertain"]),
        "contact_usable_exposures":sum(r["is_contact_exposure"] and r["is_usable_iou"] is True for r in data),
        "contact_usable_retained_exposures":sum(r["is_contact_exposure"] and r["error_kind"]=="usable_accepted" for r in data),
    }


def scopes(rows0):
    return {
        "all_regular":rows0,
        "tracker_updates_only":[r for r in rows0 if r["is_archive_tracker_update"]],
        "contact_regular":[r for r in rows0 if r["is_contact_exposure"]],
    }


def summaries(data):
    agg, local = [], []
    for policy in POLICIES:
        for m in METHODS:
            selected = [r for r in data if r["method"] == m and r["policy"] == policy]
            for name, subset in scopes(selected).items():
                agg.append(summary(subset,name,"all",m,policy))
            for trial in TRIALS:
                for name, subset in scopes([r for r in selected if r["trial"] == trial]).items():
                    local.append(summary(subset,name,trial,m,policy))
    return agg,local


def episodes(data):
    output = []
    for sequence in sorted({(r["trial"],r["method"],r["policy"]) for r in data}):
        trial,method,policy=sequence
        observations=[r for r in data if (r["trial"],r["method"],r["policy"])==sequence]
        for part in ("offline_bad_episode","withholding_episode"):
            def on(r):
                return (r["is_usable_iou"] is False if part=="offline_bad_episode" else r["state"]!="VALID")
            start = None
            for i in range(len(observations)+1):
                if i < len(observations) and on(observations[i]):
                    if start is None:
                        start = i
                    continue
                if start is None:
                    continue
                segment = observations[start:i]
                first, last = segment[0], segment[-1]
                first_withheld = next((r for r in segment if r["state"]!="VALID"), None)
                first_hard = next((r for r in segment if r["state"]=="REJECTED"), None)
                later = observations[i:]
                later_valid = next((r for r in later if r["state"]=="VALID"),None)
                later_usable = next((r for r in later if r["state"]=="VALID" and r["is_usable_iou"] is True),None)
                preceding = observations[start-1] if start else None
                prior_withholding = bool(part=="offline_bad_episode" and preceding and preceding["state"]!="VALID")
                if prior_withholding:
                    earlier = start-1
                    while earlier>0 and observations[earlier-1]["state"]!="VALID":
                        earlier -= 1
                    actual_withholding_onset = observations[earlier]
                else:
                    actual_withholding_onset = first_withheld
                output.append({
                    "trial":trial,"source_group":first["source_group"],"method":method,"policy":policy,"episode_kind":part,
                    "start_frame":first["frame_id"],"last_frame":last["frame_id"],"exposures":len(segment),
                    "start_source_s":first["source_time_s"],"last_source_s":last["source_time_s"],
                    "start_delivery_s":first["delivery_time_s"],"exposure_hold_span_s":seconds(sum(r["elapsed_ticks"] for r in segment)),
                    "first_withheld_frame":first_withheld["frame_id"] if first_withheld else None,
                    "first_withheld_state":first_withheld["state"] if first_withheld else None,
                    "true_bad_already_withheld_before_episode":prior_withholding,
                    "actual_withholding_onset_frame":actual_withholding_onset["frame_id"] if actual_withholding_onset else None,
                    "actual_withholding_onset_relative_to_episode_s":seconds(actual_withholding_onset["delivery_step"]-first["delivery_step"])
                        if actual_withholding_onset else None,
                    "delay_start_to_first_withholding_s":seconds(first_withheld["delivery_step"]-first["delivery_step"]) if first_withheld else None,
                    "first_hard_rejection_frame":first_hard["frame_id"] if first_hard else None,
                    "delay_start_to_first_hard_rejection_s":seconds(first_hard["delivery_step"]-first["delivery_step"]) if first_hard else None,
                    "first_later_valid_frame":later_valid["frame_id"] if later_valid else None,
                    "first_later_valid_delivery_s":later_valid["delivery_time_s"] if later_valid else None,
                    "delay_start_to_later_valid_s":seconds(later_valid["delivery_step"]-first["delivery_step"]) if later_valid else None,
                    "first_later_valid_detector_anchor":as_bool(later_valid["detector_valid"]) if later_valid else None,
                    "first_later_usable_valid_frame":later_usable["frame_id"] if later_usable else None,
                    "delay_start_to_later_usable_valid_s":seconds(later_usable["delivery_step"]-first["delivery_step"]) if later_usable else None,
                })
                start = None
    return output


def contact_timeline(data, track):
    frame_map = {(r["trial"],r["method"],r["frame_id"],r["policy"]):r for r in data}
    archived = csv_rows(track.file("evaluation/decision_timeline.csv"))
    output = []
    for b in archived:
        if b["method"] not in METHODS:
            continue
        trial,m = b["trial"],b["method"]
        step = int(b["decision_step"])
        age = optional_int(b["latest_regular_source_step"])
        delivered=optional_int(b["latest_regular_delivery_step"])
        fid=optional_int(b["latest_frame_id"])
        original_current=as_bool(b["tracker_current_valid"])
        tactile=as_bool(b["tactile_nonzero"])
        t_source,t_dst=optional_int(b["tactile_source_step"]),optional_int(b["tactile_delivery_step"])
        if tactile:
            need(t_source<=t_dst<=step and step-t_source<=TACTILE_LIMIT_STEPS, "Future or expired tactile in replay")
        for p in POLICIES:
            f=frame_map[trial,m,fid,p] if fid is not None else None
            if f:
                need(f["source_step"]==age and f["delivery_step"]==delivered and age<=delivered<=step,
                     "Quality row not referentially valid at decision")
                if original_current:
                    vs,vd=optional_int(f["evidence_source_step"]),optional_int(f["evidence_delivery_step"])
                    need(vs<=vd<=step and step-vs<=AGE_LIMIT_STEPS, "Expired/future original vision")
            state=f["state"] if f else "REJECTED"
            a=state=="VALID"
            if p=="Q-age" and a:
                anchor=optional_float(f["last_detector_success_time"])
                src=optional_int(f["evidence_source_step"])
                if anchor is None or step-ticks(anchor)>AGE_LIMIT_STEPS or src is None or step-src>AGE_LIMIT_STEPS:
                    state,a="REJECTED",False
            keep=original_current and a
            match=bool(keep and f and f["is_usable_iou"] is True)
            output.append({
                **b,"source_group":f["source_group"] if f else None,"decision_step":step,
                "decision_time_s":seconds(step),"policy":p,"state":state,
                "quality_available_step":f["delivery_step"] if f else None,
                "decision_interval_ticks":ticks(b["decision_interval_s"]),
                "gate_keeps_current_tracker":keep,"gate_keeps_scored_tracker":match,
                "gate_tracker_nonzero_overlap":keep and tactile,
                "gate_scored_tracker_nonzero_overlap":match and tactile,
                "gate_scored_contact_acquired_nonzero_overlap":match and tactile and f["is_contact_exposure"],
                "risk_reason":f["reason"] if f else None,
                "online_latency_scope":"archived nominal step only, actual receipt/delay unmeasured",
            })
    need(len(output)==2045*2*4,"Wrong number of original decision samples")
    return output


def time_rollup(timeline):
    counts = []
    for trial in TRIALS:
        for method in METHODS:
            for policy in POLICIES:
                for key in ("gate_tracker_nonzero_overlap","gate_scored_tracker_nonzero_overlap",
                            "gate_scored_contact_acquired_nonzero_overlap"):
                    seq = [r for r in timeline if (r["trial"],r["method"],r["policy"])==(trial,method,policy)]
                    selected=[r for r in seq if r[key]]
                    longest=current=0
                    for r in seq:
                        current=current+r["decision_interval_ticks"] if r[key] else 0
                        longest=max(longest,current)
                    counts.append({
                        "trial":trial,"method":method,"policy":policy,"scope":key,
                        "unique_regular_exposures":len({int(r["latest_frame_id"]) for r in selected}),
                        "unique_tactile_samples":len({int(r["tactile_source_step"]) for r in selected}),
                        "decision_rows":len(selected),"duration_s":seconds(sum(r["decision_interval_ticks"] for r in selected)),
                        "longest_contiguous_s":seconds(longest),
                    })
    return counts


def rotation_wxyz(quaternion):
    q = np.asarray(quaternion,dtype=float)
    need(q.shape==(4,) and np.isfinite(q).all() and np.linalg.norm(q)>0, "Bad original object quaternion")
    w,x,y,z = q/np.linalg.norm(q)
    return np.array([
        [1-2*(y*y+z*z),2*(x*y-z*w),2*(x*z+y*w)],
        [2*(x*y+z*w),1-2*(x*x+z*z),2*(y*z-x*w)],
        [2*(x*z-y*w),2*(y*z+x*w),1-2*(x*x+y*y)],
    ])


def points_in_object(event, geometry, depth, y, x):
    k = event["camera_intrinsics"]
    c = event["camera_pose"]
    z = depth[y,x].astype(float)
    positive_depth = np.isfinite(z)&(z>0)
    optical = np.column_stack(((x-k["cx"])*z/k["fx"],(y-k["cy"])*z/k["fy"],z))
    world = optical @ np.asarray(c["R_world_from_optical"],dtype=float).T + c["position_m"]
    target = geometry["object_pose"]
    local = (world-target["position_m"]) @ rotation_wxyz(target["quaternion_wxyz"])
    return local,positive_depth


def projected_context(local_points, depth_known, event, geometry, visible):
    """Track actual surface pixels across recorded poses only for an offline explanation."""
    if event is None:
        return None
    obj = geometry["object_pose"]
    c = event["camera_pose"]
    k = event["camera_intrinsics"]
    world = local_points @ rotation_wxyz(obj["quaternion_wxyz"]).T + obj["position_m"]
    previous = (world-c["position_m"]) @ np.asarray(c["R_world_from_optical"],dtype=float)
    z = previous[:,2]
    forward=depth_known & np.all(np.isfinite(previous),axis=1)&(z>0)
    safe=np.where(forward,z,1.)
    u=k["fx"]*previous[:,0]/safe + k["cx"]
    v=k["fy"]*previous[:,1]/safe + k["cy"]
    h,w=visible.shape
    outside_by_edge={"left":forward&(u<-.5),"right":forward&(u>=w-.5),
                     "top":forward&(v<-.5),"bottom":forward&(v>=h-.5)}
    outside = np.logical_or.reduce(list(outside_by_edge.values()))
    inside=forward & ~outside
    hit=np.zeros(len(z),dtype=bool)
    if inside.any():
        col=np.floor(u[inside]+.5).astype(int)
        row=np.floor(v[inside]+.5).astype(int)
        hit[inside]=visible[row,col]
    return {
        "outside_old_optical_fov":outside,
        "behind_old_camera":depth_known & np.all(np.isfinite(previous),axis=1) & (z<=0),
        "inside_old_fov_hits_old_visible_mask":hit,
        "inside_old_fov_misses_old_visible_mask":inside&~hit,
        "unknown_depth_or_projection":~depth_known | ~np.all(np.isfinite(previous),axis=1),
        **{"out_"+k:v for k,v in outside_by_edge.items()},
    }


def frame_geometry_summary(data, track, vt):
    """Break down the missing visible mask by previous frustum, not by tracking scores."""
    selected = [r for r in data if r["policy"]=="Q0"]
    by_key = unique_index(selected,frame_key,"P0 Q0 scope row")
    previous_mask_area={}
    out=[]
    for t in TRIALS:
        observation = rows(track.file("datasets/derived/tracker_approved_index/"+t+".jsonl"))
        frame_geo=unique_index(rows(vt.file(f"datasets/supervision/per_source/E02B__{t}/geometry_frames.jsonl")),
                               lambda r:r["frame_id"],"archived GT")
        predictors=unique_index((x for x in rows(track.file(f"predictions/{t}.jsonl")) if x["method"] in METHODS),
                                frame_key,"sealed prediction diagnostics")
        previous_event,previous_geometry,previous_gt = None,None,None
        historical_event,historical_geo,historical_gt = None,None,None
        preceding_gt_visible_px=None
        ever_before_truncated=False
        for event in observation:
            frame = event["frame_id"]
            geometry=frame_geo[frame]
            need(geometry["regular_sample"] and geometry["source_step"]==event["source_step"],
                 "Mixed clocks in P0 retrospective geometry")
            gt=read_mask(vt,geometry["visible_mask"],"datasets/supervision/")
            y,x=np.nonzero(gt)
            depth=np.load(track.file(event["depth"],"datasets/derived/input_assets/"),allow_pickle=False)
            need(depth.shape==gt.shape, "P0 raw depth does not align with original optical raster")
            local,known=points_in_object(event,geometry,depth,y,x)
            previous=projected_context(local,known,previous_event,previous_geometry,previous_gt)
            historical=projected_context(local,known,historical_event,historical_geo,historical_gt)
            for method in METHODS:
                key=t,method,frame
                p=by_key[key]
                diag=predictors[key]["diagnostics"]
                spread=diag.get("supported_feature_spread_xy") or [None,None]
                mask=read_mask(track,p["prediction_mask"],"predictions/",gt.shape)
                pred_at_gt=mask[y,x] if mask is not None else np.zeros(len(y),dtype=bool)
                miss=~pred_at_gt
                area=p["pred_mask_area_px"]
                old_area=previous_mask_area.get((t,method))
                info={
                    **p,"previous_regular_frame_id":previous_event["frame_id"] if previous_event else None,
                    "previous_regular_source_s":seconds(previous_event["source_step"]) if previous_event else None,
                    "previous_detector_anchor_frame_id":historical_event["frame_id"] if historical_event else None,
                    "old_pred_mask_area_px":old_area,"pred_mask_area_delta_px":area-old_area
                        if area is not None and old_area is not None else None,
                    "previous_gt_visible_px":preceding_gt_visible_px,"gt_visible_area_delta_px":int(gt.sum())-preceding_gt_visible_px
                        if preceding_gt_visible_px is not None else None,
                    "offline_previous_truncated":previous_geometry["fov_truncated"] if previous_geometry else None,
                    "offline_preceding_ever_truncated":ever_before_truncated,
                    "frozen_feature_spread_prev_bbox_x":spread[0],"frozen_feature_spread_prev_bbox_y":spread[1],
                    "frozen_point_coordinates_available":False,"strong_stress_segment":t=="view_clip_01" and 59<=frame<=64,
                    "reseed_event65":t=="view_clip_01" and frame==65,
                    "valid_visible_points_from_current_depth":int(np.count_nonzero(known)),
                    "scope":"post-seal reprojection through archived object pose only; prior mask hit no proof of exact surface visibility",
                }
                for context, tag in ((previous,"prior_regular"),(historical,"prior_detector_anchor")):
                    for category in (
                        "outside_old_optical_fov","behind_old_camera","inside_old_fov_hits_old_visible_mask",
                        "inside_old_fov_misses_old_visible_mask","unknown_depth_or_projection","out_left","out_right","out_top","out_bottom"):
                        sel = context[category] if context else None
                        info[tag+"_"+category+"_visible_px"] = int(sel.sum()) if sel is not None else None
                        info[tag+"_"+category+"_missed_by_tracker_px"] = int((sel&miss).sum()) if sel is not None else None
                out.append(info)
                previous_mask_area[t,method]=area
            previous_event,previous_geometry,previous_gt = event,geometry,gt
            preceding_gt_visible_px=int(gt.sum())
            ever_before_truncated |= bool(geometry["fov_truncated"])
            if event["accepted_detector_anchor"]:
                historical_event,historical_geo,historical_gt=event,geometry,gt
    return out


def run(root, output, config_rel):
    seal, online_store, online = bind_online(root, config_rel)
    track = Verified.archive(TRACK)
    vt = Verified.archive(VT)
    previous_cfg = read(track.file("configs/tracking_experiments.json"))
    need(previous_cfg["offline_mask_iou_diagnostic_min"] == IOU_MIN and
         ticks(previous_cfg["baseline_visual_diagnostic_age_s"]) == AGE_LIMIT_STEPS and
         ticks(previous_cfg["tactile_diagnostic_age_s"]) == TACTILE_LIMIT_STEPS, "Frozen diagnostic changed")
    data, groups = frame_metrics(online, track, vt, online_store)
    policy_summary, trial_summary = summaries(data)
    timeline = contact_timeline(data, track)
    episode_rows = episodes(data)
    mechanism = frame_geometry_summary(data,track,vt)
    overlap = time_rollup(timeline)
    if not output.exists():
        output.mkdir(parents=True)
    need(not any(output.iterdir()), "Evaluation output must be empty")
    write_csv(output / "frame_metrics.csv", data)
    write_csv(output / "policy_summary.csv", policy_summary)
    write_csv(output / "trial_summary.csv", trial_summary)
    write_csv(output / "risk_coverage.csv", [{k:r[k] for k in (
        "scope","trial","method","policy","independent_source_groups","distinct_trial_exposure_ids",
        "method_exposure_rows","scored_exposures","accepted_scored_count","false_accept","acceptance_coverage",
        "usable_retained_fraction","risk_given_accepted")} for r in policy_summary+trial_summary])
    write_csv(output / "transition_episodes.csv", episode_rows)
    write_csv(output / "contact_timeline.csv", timeline)
    write_csv(output / "contact_overlap_summary.csv", overlap)
    write_csv(output / "p0_mechanism.csv", mechanism)
    dump(output / "summary.json", {
        "design":"Frozen policy operating points on three seen archive sources; no tuning or inference over adjacent frames",
        "independent_source_groups":groups,"distinct_source_exposures":308,"distinct_decision_time_slots":2045,
        "method_exposure_rows_per_policy":616,"method_policy_frame_rows":len(data),
        "method_policy_decision_rows":len(timeline),"diagnostic_iou_min":IOU_MIN,
        "uncertain_accounting":"UNCERTAIN withheld from accepted coverage and risk; separate from hard rejections or correct/incorrect hard rejection",
        "accepted_risk":"false_accept / accepted_scored_count; undefined with zero accepted scored",
        "exposure_timing":"preserved current source to next source plus documented last archive step, measures labeled exposure spans",
        "contact_timing":"original archived nominal 100Hz decision intervals; no measured online latency",
        "trial_summary":trial_summary,"policy_summary":policy_summary,
        "contact_overlap_summary":overlap,
    })
    dump(output / "evaluation_input_lineage.json",{
        "online_seal":str(root/"audit/online_decision_seal.json"),
        "online_seal_sha256":digest(root/"audit/online_decision_seal.json"),
        "config_sha256":seal["config_sha256"],"preparation_time":"quality decisions sealed before reading original scores, poses, or GT",
        "track01_ledger_sha256":digest(TRACK/"SHA256SUMS"),"vt01_ledger_sha256":digest(VT/"SHA256SUMS"),
        "verified_track01_files":track.checked,"verified_vt01_files":vt.checked,
        "verified_sealed_quality_files":online_store.checked,
    })
    print("Post-seal evaluation: %s rows, %s time rows, %s risk/restore episodes" %
          (len(data),len(timeline),len(episode_rows)))


if __name__ == "__main__":
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--root",type=Path,required=True)
    p.add_argument("--output",type=Path)
    p.add_argument("--config",default="configs/quality_protocol.json")
    a = p.parse_args()
    r = a.root.resolve(strict=True)
    run(r,a.output or (r/"evaluation"),a.config)
