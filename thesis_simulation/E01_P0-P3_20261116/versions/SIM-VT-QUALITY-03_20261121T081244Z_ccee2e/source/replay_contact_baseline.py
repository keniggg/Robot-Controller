"""Replay the original CONTACT consume/reset methods from frame zero, without a detector."""
import argparse
from collections import Counter
import hashlib
import importlib.util
from io import BytesIO
from itertools import islice, zip_longest
import json
import math
from pathlib import Path
import sys
import time

from recover_visual_sources import PARENT, VISION, RAW, read, sha, write


METHODS = ("V1", "V2")
META_KEYS = ("run_id", "frame_id", "source_step", "source_time_s", "regular_sample", "camera_id",
             "camera_numeric_id", "camera_intrinsics", "camera_pose", "detection_scheduled",
             "accepted_detector_anchor", "prediction_valid", "delivery_step", "delivery_time_s")


def require(condition, label):
    if not condition:
        raise ValueError(label)


def canonical(value):
    return (json.dumps(value, ensure_ascii=False, allow_nan=False, sort_keys=True, separators=(",", ":")) + "\n").encode()


def reader(path):
    with path.open("r", encoding="utf-8") as stream:
        for line in stream:
            yield json.loads(line)


def source_module(root, receipt, key, alias):
    record = receipt["source_records"][key]
    path = (root / record["snapshot_path"]).resolve(strict=True)
    require(root in path.parents and sha(path) == record["sha256"], "SNAPSHOT_HASH_MISMATCH:" + key)
    spec = importlib.util.spec_from_file_location(alias, path)
    mod = importlib.util.module_from_spec(spec)
    sys.modules[alias] = mod
    spec.loader.exec_module(mod)
    return mod


def consumer(root, receipt):
    import cv2
    import numpy as np
    require(sys.version == receipt["python_version"], "PYTHON_VERSION_MISMATCH")
    actual = {}
    for name, mod in (("numpy", np), ("cv2", cv2)):
        ls = receipt["bootstrap_runtime_identity"][name]
        p = Path(mod.__file__).resolve(strict=True)
        require(mod.__version__ == ls["version"] and sha(p) == ls["sha256"], "RUNTIME_SOURCE_MISMATCH:" + name)
        actual[name] = {"version": mod.__version__, "module_file": str(p), "sha256": sha(p),
                        "matches_historical_path": str(p) == ls["file"]}
    tracker = source_module(root, receipt, "tracker", "obspilot_frozen_track01")
    quality = source_module(root, receipt, "quality", "obspilot_frozen_quality02")
    adapter = source_module(root, receipt, "adapter", "quality03_archived_adapter")

    def config(key):
        c = receipt["source_records"][key]
        path = root / c["snapshot_path"]
        require(sha(path) == c["sha256"], "SNAPSHOT_CONFIG_MISMATCH:" + key)
        return read(path)

    # The unchanged consume/reset implementations need only these four attributes.
    # The archived __init__, detector/predict methods and renderer are never invoked.
    item = object.__new__(adapter.InferenceConsumer)
    item.tracker_type, item.gate_type = tracker.TrackerSuite, quality.Gate
    item.track_config, item.gate_config = config("tracker_config"), config("quality_config")
    item.reset_sequence(0)
    runtime = {"python_version": sys.version, "python_executable": sys.executable, "modules": actual,
               "opencv_threads": cv2.getNumThreads(), "cv2_build_information_sha256":
               hashlib.sha256(cv2.getBuildInformation().encode()).hexdigest()}
    for name, path in (("opencv_native", next(iter(Path(cv2.__file__).parent.glob("cv2*.so")), None)),
                       ("numpy_multiarray", Path(np.core._multiarray_umath.__file__))):
        if path and path.is_file():
            runtime[name] = {"file": str(path), "sha256": sha(path)}
    return item, cv2, np, runtime


def asset(vision, relative, expected, verified=None):
    path = (vision / relative).resolve(strict=True)
    require(vision in path.parents, "ARCHIVE_INPUT_OUTSIDE_PARENT_VISION")
    identity = (path, expected)
    if verified is None or identity not in verified:
        require(sha(path) == expected, "ARCHIVE_INPUT_HASH_MISMATCH:" + relative)
        if verified is not None:
            verified.add(identity)
    return path


def array(np, path, dtype):
    value = np.load(path, allow_pickle=False)
    require(value.ndim == 2 and value.dtype == dtype, "ARCHIVE_ARRAY_FORMAT:" + str(path))
    return value


def differences(actual, expected, key, out):
    if type(actual) is not type(expected):
        out.append({"field": key, "kind": "discrete_type", "actual": type(actual).__name__,
                    "expected": type(expected).__name__})
    elif isinstance(actual, dict):
        for k in sorted(actual.keys() ^ expected.keys()):
            out.append({"field": key + "." + k, "kind": "missing_key"})
        for k in sorted(actual.keys() & expected.keys()):
            differences(actual[k], expected[k], key + "." + k, out)
    elif isinstance(actual, list) and len(actual) == len(expected):
        for i, (x, y) in enumerate(zip(actual, expected)):
            differences(x, y, f"{key}[{i}]", out)
    elif isinstance(actual, float):
        if actual.hex() != expected.hex():
            out.append({"field": key, "kind": "float", "actual": actual, "expected": expected,
                        "absolute_delta": abs(actual - expected)})
    elif actual != expected:
        out.append({"field": key, "kind": "discrete", "actual": actual, "expected": expected})


def mask_record(np, prediction, reported, vision, parent_version, root, out, name, verified, problems):
    if prediction is not None and not prediction.any():
        prediction = None
    if reported is not None:
        old_path = asset(vision, reported["path"], reported["sha256"], verified)
    else:
        old_path = None
    if prediction is None and old_path is None:
        return None
    if prediction is not None:
        require(prediction.dtype == np.bool_ and prediction.ndim == 2, "REPLAY_ARRAY_TYPE")
        mem = BytesIO()
        np.save(mem, prediction, allow_pickle=False)
        payload = mem.getvalue()
        fingerprint = hashlib.sha256(payload).hexdigest()
        size = int(prediction.sum())
        if old_path is not None and fingerprint == reported["sha256"] and size == reported["area_px"]:
            return {**reported, "version": parent_version, "origin": "parent_byte_exact"}
        path = out / "different_masks" / (name + ".npy")
        path.parent.mkdir(exist_ok=True)
        with path.open("xb") as stream:
            stream.write(payload)
        replay_ref = {"path": path.relative_to(root).as_posix(), "sha256": fingerprint, "area_px": size,
                      "version": root.name, "origin": "recomputed_difference"}
    else:
        replay_ref = None
    problems.append({"field": name.rsplit("_", 1)[-1], "kind": "raster", "expected": reported,
                     "actual": replay_ref,
                     "identical_pixels": bool(old_path is not None and prediction is not None and
                                              np.array_equal(prediction, array(np, old_path, np.bool_)))})
    return replay_ref


def replay(root, out, parent, limit=None, observed=False):
    source_recovery = root / "audit/visual_source_recovery.json"
    receipt = read(source_recovery)
    require(receipt["input_data_location"]["version"] == parent.name, "PARENT_RUN_VERSION")
    for relative in (VISION + "/frames.jsonl", VISION + "/detections.jsonl", VISION + "/tracking_q1.jsonl",
                     RAW + "/observation_result.json", VISION + "/sequence_reset.json"):
        p = parent / relative
        source = receipt["parent_receipts"][relative]
        require(sha(p) == source["sha256"], "PARENT_LEDGER_HASH:" + relative)
    run = read(parent / RAW / "observation_result.json")
    vision = (parent / VISION).resolve(strict=True)
    reset = read(vision / "sequence_reset.json")
    require(reset["first_run_frame_id"] == 0 and reset["consumer_history_reset"] and
            reset["tracker_and_q1_histories_reset"], "HISTORY_RESET_NOT_PROVEN")
    estimator, cv2, np, runtime = consumer(root, receipt)
    if observed:
        from flow_observer import FlowObserver
        observer = FlowObserver()
    else:
        observer = None
    out.mkdir(parents=True, exist_ok=False)
    ledger_path = out / "causal_replay_rows.jsonl"
    delta_path = out / "replay_differences.jsonl"
    flow_path = out / "flow_trace.jsonl"
    counts, diagnostics, max_delta = Counter(), Counter(), {}
    verified = set()
    clocks = (-1, -1)
    begin = time.monotonic()
    frame_reader = reader(vision / "frames.jsonl")
    det_reader = reader(vision / "detections.jsonl")
    expected = reader(vision / "tracking_q1.jsonl")
    if limit is not None:
        frame_reader = islice(frame_reader, limit)
        det_reader = islice(det_reader, limit)
        expected = islice(expected, limit*len(METHODS))
    with ledger_path.open("xb") as log, delta_path.open("xb") as delta, flow_path.open("xb") as flow:
        for i, (frame, det) in enumerate(zip_longest(frame_reader, det_reader)):
            uid = frame["frame_uid"]
            require(frame["frame_id"] == det["frame_id"] == i and
                    uid == det["frame_uid"] == f"{run['run_id']}:RUN:{i}" and
                    frame["formal_run_exposure"] and frame["consumer_completed"] and not frame["frame_dropped"] and
                    frame["regular_sample"], "FORMAL_EXPOSURE_REQUIRED:" + uid)
            require(clocks[0] < frame["source_step"] <= frame["delivery_step"] and
                    frame["source_time_s"] <= frame["delivery_time_s"] and
                    clocks[1] < frame["capture_started_ns"] < frame["capture_complete_ns"] <=
                    frame["published_ns"] <= frame["received_ns"] <= frame["used_ns"] <=
                    frame["processing_completed_ns"], "ARCHIVE_SENSOR_CLOCK:" + uid)
            clocks = (frame["source_step"], frame["processing_completed_ns"])
            accepted = frame["accepted_detector_anchor"]
            scheduled = frame["detection_scheduled"]
            require(accepted == det["accepted_detector_anchor"] and
                    frame["detection_status"] == det["status"] and
                    frame["rgb_sha256"] == det["input_sha256"] and frame["prediction_valid"] == accepted,
                    "DETECTION_DELIVERY_IDENTITY:" + uid)
            if scheduled:
                require(frame["capture_complete_ns"] <= frame["inference_started_ns"] <=
                        frame["inference_complete_ns"] <= frame["published_ns"], "DETECTOR_ORDER:" + uid)
            else:
                require(det["status"] == "not_scheduled", "UNSCHEDULED_DETECTION_USED:" + uid)
            raw_rgb = asset(vision, frame["rgb_path"], frame["rgb_sha256"], verified)
            raw_depth = asset(vision, frame["depth_path"], frame["depth_sha256"], verified)
            support_path = asset(vision, frame["support_path"], frame["support_sha256"], verified)
            rgb = cv2.imread(str(raw_rgb), cv2.IMREAD_COLOR)
            require(rgb is not None and rgb.dtype == np.uint8, "RECORDED_RGB_DECODE:" + uid)
            depth = array(np, raw_depth, np.float32)
            support = array(np, support_path, np.bool_)
            anchor = det["mask"] if accepted else None
            det_mask = array(np, asset(vision, anchor["path"], anchor["sha256"], verified), np.bool_) if anchor else None
            require(not accepted or (det_mask is not None and det_mask.any() and i == det["frame_id"]),
                    "RECEIVED_ANCHOR_MISSING:" + uid)
            packet = {"frame": {key: frame[key] for key in META_KEYS}, "rgb_bgr": rgb, "depth_m": depth,
                      "depth_support": support, "accepted_detector_mask": det_mask, "prediction_status": det["status"]}
            if observer is not None:
                observer.start(i)
            try:
                outputs = estimator.consume(packet)
            finally:
                if observer is not None:
                    for traced in observer.finish():
                        flow.write(canonical(traced))
                        counts["flow_trace_rows"] += 1
            require(tuple(outputs) == METHODS, "METHOD_ORDER")
            counts["frames"] += 1
            counts["detector_scheduled"] += int(scheduled)
            counts["accepted_detector_anchor"] += int(accepted)
            for method, (record, mask, rejected, outside) in outputs.items():
                stale = next(expected)
                require(stale["frame_uid"] == uid and stale["method"] == method, "ONLINE_RECORD_IDENTITY")
                require(all(stale[name] == frame[name] for name in ("frame_id", "source_step", "source_time_s",
                        "delivery_step", "delivery_time_s", "received_ns", "used_ns", "processing_completed_ns")), "CONSUMED_ROW_CLOCK_MISMATCH")
                problems = []
                compared = {key: stale.get(key) for key in record}
                differences(record, compared, "record", problems)
                paths = {}
                for key, value in (("mask", mask), ("rejected_proposal", rejected), ("outside_support", outside)):
                    paths[key] = mask_record(np, value, stale[key], vision, parent.name, root, out,
                                             f"{i:06d}_{method}_{key}", verified, problems)
                    counts["raster_pairs"] += 1
                    if all(x["field"] != key for x in problems if x["kind"] == "raster"):
                        counts["raster_pairs_equal"] += 1
                counts["method_rows"] += 1
                counts["q1_valid_" + method] += int(record["q1_state"] == "VALID")
                counts["candidate_masks_equal_" + method] += int(paths["mask"] is not None and
                                                                 paths["mask"]["origin"] == "parent_byte_exact")
                counts["previous_reference_consecutive_" + method] += int(record["diagnostics"].get("previous_track_frame_id") == i-1)
                counts["detector_seeds_" + method] += int(record["evidence_kind"] == "detector")
                counts["reference_refreshes_" + method] += int(record["evidence_frame_id"] == i and record["visual_valid"])
                if problems:
                    counts["different_rows"] += 1
                    for x in problems:
                        diagnostics[x["field"]] += 1
                        if x["kind"] == "float":
                            max_delta[x["field"]] = max(max_delta.get(x["field"], 0.0), x["absolute_delta"])
                    delta.write(canonical({"frame_uid": uid, "frame_id": i, "method": method, "changes": problems}))
                log.write(canonical({**record, **paths, "frame_uid": uid,
                    "raw_rgb_sha256": frame["rgb_sha256"], "raw_depth_sha256": frame["depth_sha256"],
                    "raw_support_sha256": frame["support_sha256"], "detector_message_status": det["status"],
                    "detector_accepted": accepted, "archived_output_match": not problems}))
        require(next(expected, None) is None, "ARCHIVE_TRACKER_EXCESS_ROWS")
    require(counts["frames"] == (limit if limit is not None else run["complete_visual_capture_calls"]),
            "UNEXPECTED_FORMAL_COUNT")
    output = {key: {"path": p.relative_to(root).as_posix(), "sha256": sha(p)}
              for key, p in (("replayed_rows", ledger_path), ("replay_differences", delta_path), ("flow_trace", flow_path))}
    summary = {
        "status": "PASS" if counts["different_rows"] == 0 else "DIFFERENCES",
        "scope": "offline causal replay of recorded delivered RGB-D and detector handoffs from frame zero",
        "historical_run_id": run["run_id"], "exposures": counts["frames"], "method_rows": counts["method_rows"],
        "counts": dict(counts), "raw_asset_claims_verified": len(verified),
        "float_comparison": "Python IEEE 754 float.hex exact; aggregate max absolute deltas only for differences",
        "mask_comparison": "NumPy NPY serialization SHA-256 with archive bytes separately verified; on mismatch compare per-pixel",
        "fields_with_differences": dict(diagnostics), "maximum_absolute_float_delta_by_field": max_delta,
        "runtime": runtime, "replay_wall_seconds": time.monotonic() - begin,
        "runtime_is_new_online_measurement": False, "observation_only_allowlist": list(META_KEYS),
        "prefix_limit_frames": limit, "flow_observer_used": observed,
        "original_consumer_reset_and_consume_reused": True, "detector_constructor_called": False,
        "new_physical_trials": 0, "new_mujoco_steps": 0, "new_rendered_frames": 0,
        "new_yolo_calls": 0, "hardware_connections": 0, "supervision_loaded": False,
        "source_receipt_sha256": sha(source_recovery), "outputs": output,
    }
    write(out / "causal_replay_receipt.json", summary)
    print(json.dumps({"status": summary["status"], "counts": counts, "wall_s": summary["replay_wall_seconds"]}, ensure_ascii=False))


def prefix_compare(root, full, prefix):
    full_record = read(full / "causal_replay_receipt.json")
    prefix_record = read(prefix / "causal_replay_receipt.json")
    limit = prefix_record["prefix_limit_frames"] * len(METHODS)
    require(full_record["status"] == prefix_record["status"] == "PASS", "BASELINE_REPLAY_NOT_EXACT")
    with (full / "causal_replay_rows.jsonl").open("rb") as f, (prefix / "causal_replay_rows.jsonl").open("rb") as p:
        count = 0
        for a, b in zip_longest(islice(f, limit), p):
            require(a == b, "TRUNCATING_FUTURE_CHANGED_PREFIX_OUTPUT")
            count += 1
    require(count == limit and full_record["exposures"] > prefix_record["exposures"], "PREFIX_LENGTH")
    write(full / "prefix_consistency.json", {
        "status": "PASS", "prefix_exposures": prefix_record["exposures"], "compared_method_rows": limit,
        "full_replay_exposures": full_record["exposures"], "independent_replay_starts_at_frame_zero": True,
        "prefix_reader_consumes_no_future_rgbd_or_detection_messages": True,
        "exact_canonical_json_rows": True, "full_replay_sha256": full_record["outputs"]["replayed_rows"]["sha256"],
        "prefix_replay_sha256": prefix_record["outputs"]["replayed_rows"]["sha256"],
        "prefix_output_relative": prefix.relative_to(root).as_posix(),
    })


if __name__ == "__main__":
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--root", required=True, type=Path)
    ap.add_argument("--parent", type=Path)
    ap.add_argument("--output", type=Path)
    ap.add_argument("--limit", type=int)
    ap.add_argument("--flow", action="store_true")
    ap.add_argument("--verify-prefix", type=Path)
    args = ap.parse_args()
    root = args.root.resolve(strict=True)
    out = (args.output or root / "results/baseline").resolve()
    require(root in out.parents, "OUTPUT_NOT_INSIDE_NEW_RESEARCH_VERSION")
    if args.verify_prefix:
        prefix_compare(root, out, args.verify_prefix.resolve(strict=True))
    else:
        replay(root, out, (args.parent or root.parent / PARENT).resolve(strict=True), args.limit, args.flow)
