"""Run the unchanged carton detector on documented, original-size BGR images."""
import argparse
import csv
import hashlib
import importlib.util
import json
import os
from pathlib import Path
import shutil
import time

import cv2
import numpy as np

WEIGHTS_SHA = "8aa5ff5112ac9912471323feaba61d3ecc955b91959233d57ba6c41857853ef6"
DETECTOR_SHA = "4323749c24eeb044df4ecbd14c379c156fc0c4382c2a392f76ea723ee00df619"


def sha(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def save_json(path, value):
    with path.open("x") as out:
        json.dump(value, out, indent=2, ensure_ascii=False, allow_nan=False)


def real_samples(root, base):
    source_entries = json.loads((base / "camera_history/inventory/selected_copy_manifest.json").read_text())["files"]
    selected = {entry["relative_path"]: entry for entry in source_entries}
    samples = []
    for key in sorted(selected):
        if not key.endswith("/rgb.png"):
            continue
        burst, _, frame, _ = key.split("/")
        prefix = f"{burst}/frames/{frame}"
        folder = root / "datasets/carton_real" / burst / frame
        folder.mkdir(parents=True)
        record = dict(sample_id=f"{burst}__{frame}", group="A_real", burst=burst, frame_id=frame, origin={})
        for name in ("rgb.png", "depth_rectified_unfiltered.npy", "upstream_metadata.json", "metadata.json"):
            entry = selected[f"{prefix}/{name}"]
            source = base / entry["copy_path"]
            out = folder / name
            shutil.copy2(source, out)
            if sha(out) != entry["sha256"]:
                raise ValueError("Real data hash mismatch: " + key)
            record["origin"][name] = entry
        record.update(rgb_path=str((folder / "rgb.png").relative_to(root)),
                      depth_path=str((folder / "depth_rectified_unfiltered.npy").relative_to(root)),
                      depth_scale_m=9.999999747378752e-05,
                      metadata_path=str((folder / "upstream_metadata.json").relative_to(root)),
                      clock=json.loads((folder/"metadata.json").read_text()).get("pair"),
                      pose_scope="fixed camera burst; A and B are separate positions")
        samples.append(record)
    if len(samples) != 30:
        raise ValueError(f"expected the 30 frozen real RGB-D pairs, got {len(samples)}")
    save_json(root / "datasets/carton_real/index.json", samples)
    return samples


def predict(root, base, domain, sim_index, output_name):
    prior = base / "source_snapshot/active_worktree"
    weights = prior / "carton_segment_model/best.pt"
    detector_file = prior / "src/alicia_flexible_grasp_supervisor/src/alicia_flexible_grasp/vision/yolov8_detector.py"
    if sha(weights) != WEIGHTS_SHA or sha(detector_file) != DETECTOR_SHA:
        raise ValueError("frozen model or detector source SHA mismatch")
    out = root / "datasets/carton_predictions" / output_name
    out.mkdir()
    copies = root / "source_snapshot"
    if not (copies / "yolov8_detector.py").exists():
        shutil.copy2(detector_file, copies / "yolov8_detector.py")
    for key, name in (("YOLO_CONFIG_DIR", "ultralytics"), ("TORCH_HOME", "torch"), ("XDG_CACHE_HOME", "cache")):
        location = root / "logs" / name
        location.mkdir(exist_ok=True)
        os.environ[key] = str(location)
    import torch
    import ultralytics

    torch.set_num_threads(2)
    cv2.setNumThreads(1)
    spec = importlib.util.spec_from_file_location("frozen_detector", copies/"yolov8_detector.py")
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    parameters = dict(conf=0.5, iou=0.45, device="cpu", imgsz=640, expected_task="segment",
                      require_instance_mask=True, target_class="carton")
    model = module.YOLOv8ObjectDetector(str(weights), **parameters)
    if model.model.names != {0: "carton"} or model.model.task != "segment":
        raise ValueError("unexpected class map or task")
    raw_counts = {}
    direct_predict = model.model.predict

    def record_same_prediction(*args, **kwargs):
        results = direct_predict(*args, **kwargs)
        raw_counts["box_count"] = sum(len(result.boxes) for result in results if result.boxes is not None)
        raw_counts["instance_mask_count"] = sum(len(result.masks) for result in results if result.masks is not None)
        return results

    model.model.predict = record_same_prediction
    samples = real_samples(root, base) if domain == "real" else json.loads((root/sim_index).read_text())
    if domain == "simulation":
        for sample in samples:
            if Path(sample["rgb_path"]).parent.parent != Path(sim_index).parent:
                raise ValueError("simulation index points to a different render attempt")
            if sample["status"] != "rendered" or not sample["target_pixels"]:
                raise ValueError("simulation attempt has an invalid target render")
    rows = []
    with (out/"progress.jsonl").open("x") as progress:
        for sample in samples:
            im_path = root / sample["rgb_path"]
            im = cv2.imread(str(im_path))
            if im is None or im.shape != (489, 653, 3):
                raise ValueError("unexpected input image " + str(im_path))
            start = time.perf_counter()
            detection, mask = model.detect(im)
            elapsed = time.perf_counter() - start
            row = {**sample, "input_sha256": sha(im_path), "inference_wall_s": elapsed,
                   "status": "no_detection", "confidence": None, "bbox_xywh": None,
                   "mask_pixels": 0, "predicted_mask_path": None, "centroid_xy": None,
                   "mask_depth_median_m": None, "mask_depth_valid_fraction": None,
                   "yolo_weights_sha256": WEIGHTS_SHA, "class_id": None, "class_name": None,
                   "same_call_ultralytics_output_counts": dict(raw_counts),
                   "rejection_reason": "no_box_at_frozen_thresholds" if raw_counts["box_count"] == 0
                       else "deployment_wrapper_not_accepted"}
            if mask is not None:
                mask_path = out / (sample["sample_id"] + "_mask.npy")
                np.save(mask_path, mask != 0, allow_pickle=False)
                row.update(status="detected", rejection_reason=None, confidence=detection["confidence"],
                           bbox_xywh=detection["bbox"], centroid_xy=detection["mask_centroid"],
                           mask_pixels=int(np.count_nonzero(mask)), class_id=detection["class_id"],
                           class_name=detection["label"], predicted_mask_path=str(mask_path.relative_to(root)))
                if row.get("depth_path"):
                    depth = np.load(root/row["depth_path"], allow_pickle=False)
                    values = depth[mask != 0] * row.get("depth_scale_m", 1)
                    valid = values[np.isfinite(values) & (values > .03) & (values < 2.)]
                    row["mask_depth_valid_fraction"] = len(valid)/len(values)
                    if len(valid):
                        row["mask_depth_median_m"] = float(np.median(valid))
            rows.append(row)
            progress.write(json.dumps(row, ensure_ascii=False, allow_nan=False) + "\n")
            progress.flush()
    save_json(out/"predictions.json", rows)
    save_json(out/"runtime.json", {"parameters": parameters, "weights_path": str(weights),
              "weights_sha256": WEIGHTS_SHA, "detector_sha256": DETECTOR_SHA, "torch": torch.__version__,
              "ultralytics": ultralytics.__version__, "opencv": cv2.__version__, "load_and_infer_device": "cpu",
              "input_bgr": "original saved PNG, no external resizing/cropping", "results": len(rows)})
    for group in sorted({r.get("burst", r["group"]) for r in rows}):
        subset = [r for r in rows if r.get("burst", r["group"]) == group]
        print(group, sum(r["status"]=="detected" for r in subset), "/", len(subset), flush=True)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("root", type=Path)
    parser.add_argument("domain", choices=("real", "simulation"))
    parser.add_argument("--sim-index", default="datasets/carton_sim_v3/index.json")
    parser.add_argument("--output-name", choices=("real", "simulation", "simulation_v3_verified"), default="simulation_v3_verified")
    args = parser.parse_args()
    root = args.root.resolve(strict=True)
    from storage_guard import verify
    verify(root)
    os.chdir(root/"logs")
    predict(root, root.parent.parent, args.domain, args.sim_index, args.output_name)
