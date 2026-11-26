"""Independent readback of sealed Q2 decisions. No replay or inference."""
import argparse
import ast
from collections import Counter, defaultdict
import csv
import hashlib
import json
from pathlib import Path


METHODS = ("V1", "V2")
CONTACT = "SIM-VT-CONTACT-COOBS-01_20261121T065251Z_efc508"
TRAJ = "SIM-VT-QUALITY-TRAJ-01_20261121T044849Z_8ea49b"
TRACK = "SIM-VT-TRACK-01_20261119T072254Z_4f4936"
REQUIRED = {("CONTACT", "nominal"), ("view_contact_01", "nominal_archive"),
            ("view_clip_01", "nominal_archive")}
REQUIRED.update((seq, branch) for seq in ("N1", "N2", "N3")
                for branch in ("native", "assumed_detector_delivery_gap"))


def require(condition, reason):
    if not condition:
        raise ValueError(reason)


def digest(path):
    hasher = hashlib.sha256()
    with path.open("rb") as source:
        for block in iter(lambda: source.read(1024 * 1024), b""):
            hasher.update(block)
    return hasher.hexdigest()


def load(path):
    return json.loads(path.read_bytes())


def jsonl(path):
    with path.open(encoding="utf-8") as stream:
        return [json.loads(line) for line in stream]


def csv_rows(path):
    with path.open(encoding="utf-8-sig", newline="") as stream:
        return list(csv.DictReader(stream))


def unique(rows, key):
    result = {}
    for row in rows:
        index = key(row)
        require(index not in result, f"Duplicate {index}")
        result[index] = row
    return result


def audit(root):
    protocol_path = root / "configs/minimal_change_protocol.json"
    input_dir = root / "configs/regression_observations"
    decision_dir = root / "results/regression_q2_decisions"
    metric_dir = root / "results/regression_metrics"
    prediction_path = decision_dir / "q2_prediction_seal.json"
    input_path = input_dir / "observation_input_seal.json"
    score_path = metric_dir / "regression_score_receipt.json"
    decisions_path = decision_dir / "q2_decisions.jsonl"
    exposure_table = metric_dir / "regression_exposure_results.csv"
    baseline_path = root / "results/baseline/causal_replay_rows.jsonl"
    baseline_seal = root / "results/baseline/causal_replay_receipt.json"
    diagnosis_path = root / "results/diagnosis/pixel_quality_full.csv"
    protocol, inputs, prediction, score = map(load, (protocol_path, input_path, prediction_path, score_path))
    require(protocol["status"] == "FROZEN_BEFORE_CANDIDATE_SCORING"
            and protocol["branch"] == "B_Q2_REGION_SUPPORT_ONLY"
            and protocol["frozen_iou_minimum"] == score["score_io_u_threshold"] == 0.50
            and protocol["formal_m0_m6"] == "HOLD"
            and not protocol["threshold_sweep_or_second_branch"], "Frozen protocol identity")
    require(prediction["status"] == score["status"] == "PASS"
            and prediction["supervision_loaded"] is False and inputs["truth_opened"] is False
            and score["only_seen_condition_regressions"], "Staged seal validity")
    require(prediction["new_mj_steps"] == prediction["new_yolo_calls"] ==
            score["new_mj_steps"] == score["detector_calls"] == inputs["new_detector_calls"] == 0,
            "New execution forbidden")
    require(prediction["pre_registered_protocol_sha256"] == digest(protocol_path)
            and prediction["observation_input_seal_sha256"] == digest(input_path)
            and prediction["decisions_sha256"] == score["source_decisions_sha256"] == digest(decisions_path),
            "Decision, preregistration or input digest mismatch")
    for entry in [protocol["source"], protocol["configuration"], protocol["code_diff"], *protocol["diagnostic_sources"]]:
        require(digest(root / entry["path"]) == entry["sha256"], f"Changed preregistration input {entry['path']}")
    require(prediction["q2_code_sha256"] == protocol["source"]["sha256"] and
            prediction["q2_config_sha256"] == protocol["configuration"]["sha256"], "Wrong Q2 code or configuration")
    for name, sha in score["result_sha256"].items():
        require(digest(metric_dir / name) == sha, f"Changed score {name}")

    module = ast.parse((root / protocol["source"]["path"]).read_text(encoding="utf-8"))
    imports = {alias.name for node in ast.walk(module) if isinstance(node, ast.Import) for alias in node.names}
    require(imports == {"math", "cv2", "numpy"}
            and not any(isinstance(node, ast.ImportFrom) for node in ast.walk(module)), "Foreign Q2 imports")
    gate_class = next(node for node in module.body if isinstance(node, ast.ClassDef) and node.name == "RegionSupportQ2")
    parameters = {node.name: [arg.arg for arg in node.args.args] for node in gate_class.body
                  if isinstance(node, ast.FunctionDef)}
    require(parameters["anchor"] == ["self", "rgb_bgr", "accepted_detector_mask"]
            and parameters["evaluate"] == ["self", "rgb_bgr", "candidate_mask"], "Unexpected Q2 arguments")

    versions = root.parent
    parent_inventory = {}
    sources_verified = {}
    parent_ids = root / "configs/parent_versions.json"
    declared_parents = {row["relative_to_versions_root"]: row["sha256sums_sha256"]
                        for row in load(parent_ids).values()}

    def verify_source(relative, claimed=None):
        path = Path(relative)
        require(not path.is_absolute() and ".." not in path.parts and len(path.parts) > 1, "Unsafe asset path")
        parent, *parts = path.parts
        if parent not in parent_inventory:
            inventory = versions / parent / "SHA256SUMS"
            require(digest(inventory) == declared_parents[parent], f"Changed parent seal {parent}")
            entries = inventory.read_text(encoding="utf-8").splitlines()
            parent_inventory[parent] = {name: sha for sha, name in (line.split("  ", 1) for line in entries)}
        relative_name = Path(*parts).as_posix()
        declared = parent_inventory[parent].get(relative_name)
        require(declared is not None and (claimed is None or declared == claimed), f"Asset absent from source seal {path}")
        actual = versions / path
        if path not in sources_verified:
            require(actual.resolve(strict=True) == actual, f"Asset indirection {path}")
            sources_verified[path] = digest(actual)
        require(sources_verified[path] == declared, f"Asset changed {path}")
        return actual

    candidate_paths = set()

    def verify_candidate(ref):
        if ref:
            verify_source(ref["path"], ref["sha256"])
            candidate_paths.add(ref["path"])

    def original_anchor_events(sequence, branch):
        if sequence.startswith("view_"):
            path = verify_source(f"{TRACK}/datasets/derived/tracker_approved_index/{sequence}.jsonl")
            anchors = {}
            for row in jsonl(path):
                if row["accepted_detector_anchor"]:
                    require(row["prediction_valid"] and row["detection_scheduled"] and row["ingest_allowed"]
                            and row["source_step"] <= row["delivery_step"], "Historical anchor not admitted")
                    path = f"{TRACK}/{row['prediction_mask']}"
                    anchors[row["frame_id"]] = (path, None, row["delivery_step"])
            return anchors
        prefix = f"{CONTACT}/raw/contact_attempt_001/vision" if sequence == "CONTACT" else f"{TRAJ}/runs/{sequence}/vision"
        exposures = unique(jsonl(verify_source(f"{prefix}/frames.jsonl")), lambda r: r["frame_id"])
        admitted = None
        if sequence != "CONTACT":
            seal = load(verify_source(f"{TRAJ}/replays/{sequence}/prediction_seal.json"))
            trace = seal["branches"][branch]["deliveries"]
            delivery = verify_source(f"{TRAJ}/{trace['path']}", trace["sha256"])
            admitted = {row["frame_id"] for row in jsonl(delivery)
                        if row["branch_anchor_accepted"] and row["native_detection_used_as_input"]}
        anchors = {}
        for det in jsonl(verify_source(f"{prefix}/detections.jsonl")):
            fid = det["frame_id"]
            if not det["accepted_detector_anchor"] or (admitted is not None and fid not in admitted):
                continue
            row = exposures[fid]
            require(det["scheduled"] and row["accepted_detector_anchor"] and det["frame_uid"] == row["frame_uid"]
                    and det["source_step"] == row["source_step"]
                    and row["capture_complete_ns"] <= det["inference_complete_ns"] <= det["status_available_ns"]
                    <= row["published_ns"] <= row["received_ns"] <= row["used_ns"], f"Future source anchor {sequence}/{fid}")
            anchors[fid] = (f"{prefix}/{det['mask']['path']}", det["mask"]["sha256"], row["delivery_step"])
        require(admitted is None or set(anchors) == admitted, f"Delivery branch admission mismatch {sequence}/{branch}")
        return anchors

    baseline = unique(jsonl(baseline_path), lambda row: (row["frame_id"], row["method"]))
    baseline_receipt = load(baseline_seal)
    require(baseline_receipt["status"] == "PASS" and len(baseline) == 2026
            and baseline_receipt["outputs"]["replayed_rows"]["sha256"] == digest(baseline_path),
            "Independent CONTACT replay missing")
    truth_scores = unique(csv_rows(diagnosis_path), lambda row: (int(row["frame_id"]), row["method"]))
    require(set(truth_scores) == set(baseline), "Independent CONTACT scoring coverage differs")
    source_rows = unique(jsonl(decisions_path), lambda row: (row["sequence"], row["observation_branch"],
                                                           row["frame_id"], row["method"]))
    scored = unique(csv_rows(exposure_table), lambda row: (row["sequence"], row["observation_branch"],
                                                         int(row["frame_id"]), row["method"]))
    require(set(source_rows) == set(scored)
            and len(scored) == prediction["scored_rows"] == score["score_rows"], "Final scoring roster differs")

    compared = set()
    contact = set()
    seen_groups = set()
    coverage = []
    counters = Counter()
    source_identifiers = defaultdict(set)
    for name, sha in inputs["files"].items():
        input_file = input_dir / name
        require(digest(input_file) == sha, f"Changed observation file {name}")
        obs = load(input_file)
        meta = obs["metadata"]
        group = meta["sequence"], meta["observation_branch"]
        require(group in REQUIRED and group not in seen_groups and meta["seen_data"], f"Unexpected group {group}")
        seen_groups.add(group)
        frame_totals = Counter()
        anchors = 0
        expected_anchors = original_anchor_events(*group)
        previous = (-1, -1.0)
        for frame in obs["frames"]:
            key = (*group, frame["frame_id"])
            clock = frame["delivery_step"], frame["delivery_time_s"]
            require(frame["source_step"] <= clock[0] and frame["source_time_s"] <= clock[1]
                    and clock[0] > previous[0] and clock[1] > previous[1], f"Illegal delivery order {key}")
            previous = clock
            anchor = frame["accepted_anchor"]
            original_anchor = expected_anchors.get(frame["frame_id"])
            require(frame["anchor_newly_delivered"] is (anchor is not None) is (original_anchor is not None),
                    f"Anchor presence mismatch {key}")
            if anchor is not None:
                path, sha, step = original_anchor
                require(anchor["path"] == path and sha in (None, anchor["sha256"])
                        and step == clock[0], f"Anchor from another exposure {key}")
                anchors += 1
                verify_candidate(anchor)
            for method in METHODS:
                row_key = (*key, method)
                comparable = source_rows[row_key]
                score_row = scored[row_key]
                original = frame["methods"][method]
                compared.add(row_key)
                fields = ("frame_uid", "source_step", "source_time_s", "delivery_step", "delivery_time_s",
                          "rgb", "depth", "anchor_newly_delivered", "accepted_anchor")
                require(all(comparable[k] == frame[k] for k in fields)
                        and all(comparable[k] == original[k] for k in original), f"Altered Q2 input {row_key}")
                require(comparable["q2_anchor_updates_so_far"] == anchors, f"Future or unsolicited anchor {row_key}")
                if anchors == 0:
                    require(comparable["q2_features"]["anchor_status"] == "NO_DELIVERED_ANCHOR",
                            f"Undelivered reference used {row_key}")
                q1 = comparable["q1_state"]
                q2 = comparable["q2_state"]
                expected = comparable["q2_raw_status"] if q1 == "VALID" else ("UNKNOWN" if q1 == "UNCERTAIN" else q1)
                require(q2 == expected and q2 in {"VALID", "UNKNOWN", "REJECTED"}, f"Q2 upgraded original gate {row_key}")
                available = q2 == "VALID"
                candidate = comparable["candidate_mask"]
                verify_candidate(candidate)
                require((not available or candidate is not None)
                        and comparable["q2_visual_available"] is available
                        and comparable["q2_visual"] == (candidate if available else None)
                        and comparable["q2_is_new_observation"] is (available and original["is_new_observation"]),
                        f"Q2 publication fields inconsistent {row_key}")
                require(score_row["candidate_sha256"] == (candidate or {}).get("sha256", "")
                        and score_row["q2_state"] == q2, f"Scoring candidate or gate changed {row_key}")
                require(score_row["q2_visual_available"] == str(available)
                        and score_row["q2_is_new_observation"] == str(available and original["is_new_observation"]),
                        f"Evaluation misreported availability {row_key}")
                frame_totals[f"{method}_{q2}"] += 1
                counters[f"{q2}_method_rows"] += 1
                if group == ("CONTACT", "nominal"):
                    ref_key = frame["frame_id"], method
                    ref = baseline[ref_key]
                    scored_truth = truth_scores[ref_key]
                    require(ref["mask"]["sha256"] == candidate["sha256"] == scored_truth["pred_sha256"]
                            and ref["frame_uid"] == comparable["frame_uid"]
                            and ref["detector_accepted"] is (anchor is not None)
                            and ref["delivery_step"] == clock[0], f"CONTACT replay disagreement {row_key}")
                    require(score_row["truth_sha256"] == scored_truth["visible_truth_sha256"], f"Changed CONTACT truth {row_key}")
                    for metric, alias in (("tp", "tp_px"), ("fp", "fp_px"), ("fn", "fn_px"),
                                          ("iou", "mask_iou"), ("precision", "precision"), ("recall", "recall")):
                        require(float(score_row[metric]) == float(scored_truth[alias]), f"Changed CONTACT score {metric} {row_key}")
                    contact.add(ref_key)
        rollout = meta["rollout_id"]
        require(anchors == len(expected_anchors), f"Missed original anchor {group}")
        source_identifiers["rollouts"].add(rollout)
        source_identifiers["physical_source_group_ids"].add(meta["physical_source_group_id"])
        source_identifiers["initialization_group_ids"].add(meta["initialization_group_id"])
        counters["accepted_anchor_events_including_derived_branches"] += anchors
        coverage.append(dict(sequence=group[0], branch=group[1], exposures=len(obs["frames"]),
                             rollout_id=rollout, physical_source_group_id=meta["physical_source_group_id"],
                             initialization_group_id=meta["initialization_group_id"], accepted_anchors=anchors,
                             q2_method_row_counts=dict(frame_totals)))
    require(seen_groups == REQUIRED and compared == set(source_rows) and contact == set(baseline),
            "Incomplete output coverage")
    require(counters["accepted_anchor_events_including_derived_branches"] == prediction["actual_delivered_anchors"],
            "Aggregate anchor counts differ")
    verified_paths = (protocol_path, input_path, prediction_path, decisions_path, score_path, exposure_table,
                      baseline_seal, baseline_path, diagnosis_path, parent_ids, root / protocol["source"]["path"],
                      root / protocol["configuration"]["path"])
    return dict(status="PASS", scope="independent readback, no models or vision functions called",
                calculated_method_rows=len(compared), contact_exposures=len({frame for frame, _ in contact}),
                contact_supervised_rows_exact=len(contact), source_anchored_candidate_or_detector_files=len(candidate_paths),
                sealed_parent_assets_verified=len(sources_verified),
                online_inference_delivery_evaluated=False, new_physical_source_groups=0,
                derived_branches_count_as_independent=False, counts=dict(counters), coverage=coverage,
                source_identifiers={k: sorted(v, key=str) for k, v in source_identifiers.items()},
                new_mujoco_steps=0, new_renders=0, new_yolo_calls=0, new_hardware_connections=0,
                blocked_at_gate_1_historical=True, formal_m0_m6="HOLD",
                sha256={p.relative_to(root).as_posix(): digest(p) for p in verified_paths})


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--root", required=True, type=Path)
    parser.add_argument("--receipt", type=Path)
    args = parser.parse_args()
    result = audit(args.root.resolve(strict=True))
    output = json.dumps(result, ensure_ascii=False, indent=2) + "\n"
    if args.receipt:
        with args.receipt.open("x", encoding="utf-8") as stream:
            stream.write(output)
    else:
        print(output, end="")
