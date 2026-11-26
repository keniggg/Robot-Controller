"""Read-only independent nominal early-contact history cross-check."""
import argparse
from collections import Counter
import csv
from hashlib import sha256
import json
from pathlib import Path

DT = .002
EPS = 1e-8

def checksum(path):
    return sha256(path.read_bytes()).hexdigest()

def run(root):
    seal = dict(line.rstrip("\n").split("  ")[::-1] for line in (root/"SHA256SUMS").open())
    files = {}
    def path(rel):
        raw = root / rel
        h = checksum(raw)
        if h != seal[rel]:
            raise RuntimeError(f"Source checksum mismatch: {rel}")
        files[rel] = h
        return raw
    def jsonl(rel):
        with path(rel).open() as f:
            return [json.loads(line) for line in f]
    cfg = json.loads(path("configs/diagnostic_protocol.json").read_text())
    with path("datasets/source_group_registry.csv").open() as f:
        groups = [r for r in csv.DictReader(f) if r["cohort"] == "E02B_CARTON_REAL_001_PROXY" and r["condition"] == "nominal"]
    assert len(groups) == len(set(r["source_group"] for r in groups)) == 11
    limit = round(cfg["visual_time_age_candidate_s"]/DT)
    touch_limit = round(cfg["tactile_age_s"]/DT)
    depth = cfg["positive_visual_depth_score_candidate"]

    def good_visual(r):
        # Event quality is inherited from archived build_pairs.py before the as-of age window.
        return r["rgbd_available"] and r["prediction_valid"] and (
            isinstance(r["predicted_support_depth_valid_ratio"], (int, float))
            and r["predicted_support_depth_valid_ratio"] >= depth)

    def causal(clock):
        for frame in clock:
            assert frame["source_step"] <= frame["delivery_step"]
            assert abs(frame["source_step"] * DT-frame["source_time_s"]) < EPS
            assert abs(frame["delivery_step"] * DT-frame["delivery_time_s"]) < EPS

    def seconds(n):
        return round(n*DT, 12)

    entries = []
    for group in groups:
        obs = group["observation_path"]
        phy = jsonl("datasets/supervision/per_source/" + group["source_id"] + "/physics_labels.jsonl")
        vi = jsonl(obs + "/visual_events.jsonl")
        ta = jsonl(obs + "/abstract_deliveries.jsonl")
        de = jsonl(obs + "/paired_decisions.jsonl")
        causal(vi)
        causal(ta)
        assert all((i == x["step"] and abs(x["time_s"] - i*DT) < EPS) for i, x in enumerate(phy))
        contacts = set(p["step"] for p in phy if p["label_valid"] and p["contact_label"] != "no_contact")
        physical = min(contacts, default=None)
        samples = [t for t in ta if t["valid_left"] and t["valid_right"] and
                   any(t[side] > 0 for side in ("left", "right")) and
                   t["delivery_step"]-t["source_step"] <= touch_limit]
        first = min(samples, key=lambda t: (t["delivery_step"], t["source_step"]), default=None)
        query = ({k: first[k] for k in ("source_step", "delivery_step")} if first else None)
        cited = [r for r in de if query is not None and all(r["tactile"][k] == v for k,v in query.items()) and r["tactile"]["both_valid"]]
        dec = cited[0]["decision_step"] if cited else None
        if dec is not None:
            assert first["source_step"] <= first["delivery_step"] <= dec
            assert cited[0]["tactile"]["left"] == first["left"] and cited[0]["tactile"]["right"] == first["right"]
        delivery = first["delivery_step"] if first else None
        gates = {"physical_contact": physical, "nonzero_tactile_acquisition": first["source_step"] if first else None,
                 "nonzero_tactile_delivery": delivery, "decision_using_exact_sample": dec}
        vp = [r for r in vi if good_visual(r)]
        before = [r for r in vp if physical is not None and r["source_step"] < physical]
        late = [r["frame_id"] for r in before if r["delivery_step"] > physical]
        def prior_at(step):
            if step is None:
                return None
            eligible = [r for r in before if r["source_step"] <= r["delivery_step"] <= step]
            cand = max(eligible, key=lambda r: (r["source_step"], r["delivery_step"]), default=None)
            if not cand:
                return None
            age = step-cand["source_step"]
            return {**{k:cand[k] for k in ("frame_id", "source_step", "delivery_step", "prediction_valid",
                     "predicted_support_depth_valid_ratio", "delivery_scope", "real_online_inference_delivery_time_s")},
                    "age_s": seconds(age), "within_frozen_diagnostic_window": age <= limit}
        def rgbd_at(step):
            if step is None:
                return None
            elig = [r for r in vi if r["source_step"] <= r["delivery_step"] <= step and r["rgbd_available"]]
            cand = max(elig, key=lambda r: (r["source_step"], r["delivery_step"]), default=None)
            return {**{k:cand[k] for k in ("frame_id", "source_step", "detection_status")},
                    "age_s":seconds(step-cand["source_step"])} if cand else None
        tactile_counts = Counter(
            "missing" if r["tactile"]["source_step"] is None else
            "unusable" if not r["tactile"]["both_valid"] else
            "valid_nonzero" if any(r["tactile"][side] > 0 for side in ("left","right")) else
            "valid_zero" for r in de)
        contact_dec = [r for r in de if r["decision_step"] in contacts]
        fresh_contact = [r["decision_step"] for r in contact_dec if (p := prior_at(r["decision_step"])) and p["within_frozen_diagnostic_window"]]
        entries.append({"source_id":group["source_id"], "source_group":group["source_group"],
                        "original_exposures": len(vi), "scheduled_detections": sum(r["detection_scheduled"] for r in vi),
                        "quality_pass_exposures":len(vp), "quality_pass_exposures_sim_contact":sum(r["source_step"] in contacts for r in vp),
                        "decision_rows":len(de), "contact_decision_rows":len(contact_dec), "fresh_prior_contact_decision_steps":fresh_contact,
                        "decision_tactile_status_counts":dict(tactile_counts), "any_physical_contact":physical is not None,
                        "event_steps":gates, "event_times_s":{k:seconds(v) if v is not None else None for k,v in gates.items()},
                        "first_tactile":first, "prior":{k:prior_at(v) for k,v in gates.items()},
                        "latest_rgbd":{k:rgbd_at(v) for k,v in gates.items()},
                        "precontact_exposure_after_contact_delivery_frame_ids":late,
                        "final_quality_pass_exposure":{k:vp[-1][k] for k in ("frame_id","source_step","source_time_s","delivery_step")} if vp else None})
    rollup = {k:sum(r[k] for r in entries) for k in ("original_exposures","scheduled_detections","quality_pass_exposures",
              "quality_pass_exposures_sim_contact","decision_rows","contact_decision_rows","any_physical_contact")}
    rollup["fresh_prior_contact_decisions"] = sum(len(r["fresh_prior_contact_decision_steps"]) for r in entries)
    rollup["groups_with_any_quality_pass_exposure"] = sum(r["quality_pass_exposures"]>0 for r in entries)
    rollup["groups_with_nonzero_tactile_and_citing_decision"] = sum(r["event_steps"]["decision_using_exact_sample"] is not None for r in entries)
    rollup["groups_with_any_precontact_candidate_as_of_contact"] = sum(r["prior"]["physical_contact"] is not None for r in entries)
    rollup["groups_with_late_delivery_of_precontact_frame"] = sum(bool(r["precontact_exposure_after_contact_delivery_frame_ids"]) for r in entries)
    rollup["decision_tactile_status_counts"] = dict(sum((Counter(r["decision_tactile_status_counts"]) for r in entries), Counter()))
    return {"summary":rollup,"groups":entries,"input_sha256":files,
            "baseline_root":str(root),"scope":"archive-only independent integer-step as-of test; no live delivery claims"}

if __name__ == "__main__":
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--root", type=Path, required=True)
    p.add_argument("--output", type=Path, required=True)
    a = p.parse_args()
    with a.output.open("x") as f:
        json.dump(run(a.root), f, ensure_ascii=False, indent=2, allow_nan=False)
        f.write("\n")
