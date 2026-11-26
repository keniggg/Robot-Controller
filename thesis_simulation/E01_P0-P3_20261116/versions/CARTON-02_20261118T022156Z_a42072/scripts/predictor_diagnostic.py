"""Inspect missing post-threshold predictor outputs without changing frozen parameters."""
import argparse
import importlib.util
import os
from pathlib import Path
import time

from scope import BASE, PRIOR, sha, read_json, verify, write_json


def main(root):
    verify(root)
    os.chdir(root / "logs")
    for env, folder in (("YOLO_CONFIG_DIR", "ultralytics"), ("TORCH_HOME", "torch"),
                        ("XDG_CACHE_HOME", "cache")):
        scratch = root / "logs" / folder
        scratch.mkdir(exist_ok=True)
        os.environ[env] = str(scratch)
    import cv2
    import numpy as np
    import torch
    import ultralytics

    cv2.setNumThreads(1)
    torch.set_num_threads(2)
    manifest = read_json(PRIOR / "carton_experiment_manifest.json")
    saved_predictions = PRIOR / "datasets/carton_predictions/real/predictions.json"
    wrapper = PRIOR / "source_snapshot/yolov8_detector.py"
    weights = BASE / "source_snapshot/active_worktree/carton_segment_model/best.pt"
    runtime = read_json(saved_predictions.parent / "runtime.json")
    for file, expected in [(saved_predictions, manifest["files"][str(saved_predictions.relative_to(PRIOR))]),
                           (wrapper, runtime["detector_sha256"]), (weights, runtime["weights_sha256"])]:
        if sha(file) != expected:
            raise ValueError(f"Wrong frozen file {file}")
    spec = importlib.util.spec_from_file_location("frozen_detector", wrapper)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    model = module.YOLOv8ObjectDetector(str(weights), **runtime["parameters"])
    if model.model.names != {0: "carton"} or model.model.task != "segment":
        raise ValueError("Unexpected frozen class map or task")
    calls = []
    direct_predict = model.model.predict

    def capture(*args, **kwargs):
        results = direct_predict(*args, **kwargs)
        calls.append({
            "result_count": len(results),
            "box_count": sum(len(row.boxes) for row in results if row.boxes is not None),
            "mask_count": sum(len(row.masks) for row in results if row.masks is not None),
            "predict_parameters": {key: kwargs.get(key) for key in ("conf", "iou", "imgsz", "device")},
        })
        return results

    model.model.predict = capture
    old_rows = read_json(saved_predictions)
    # B requires stage attribution; the repeat miss and A anchor check whether that
    # mechanism differs and whether the instrumentation preserves the prior output.
    selected = [row for row in old_rows if row["burst"].startswith("B_")
                or (row["burst"].startswith("A_") and row["frame_id"] == "000000")
                or (row["burst"].startswith("repeat_") and row["status"] != "detected")]
    out = root / "results/failure_cases"
    out.mkdir(exist_ok=True)
    rows = []
    for old in selected:
        rgb = PRIOR / old["rgb_path"]
        if sha(rgb) != old["input_sha256"]:
            raise ValueError(f"RGB mismatch {rgb}")
        image = cv2.imread(str(rgb))
        if image is None or image.shape != (489, 653, 3):
            raise ValueError(f"Invalid frozen RGB {rgb}")
        count_before = len(calls)
        start = time.perf_counter()
        detection, mask = model.detect(image)
        elapsed = time.perf_counter() - start
        if len(calls) != count_before + 1:
            raise RuntimeError("Expected exactly one predictor call per image")
        status = "detected" if mask is not None else "no_detection"
        if status != old["status"]:
            raise ValueError(f"Original wrapper output failed to reproduce: {rgb}")
        prior_anchor_equal = None
        if mask is not None:
            prior_anchor_equal = bool(np.array_equal(mask != 0, np.load(
                PRIOR / old["predicted_mask_path"], allow_pickle=False)))
            if not prior_anchor_equal or detection["confidence"] != old["confidence"]:
                raise ValueError("Positive control prediction mismatch")
        row = dict(sample_id=old["sample_id"], view=old["burst"].split("_",1)[0],
                   frame_id=old["frame_id"], rgb_path=str(rgb), rgb_sha256=old["input_sha256"],
                   status=status, wall_s=elapsed, prior_anchor_mask_equal=prior_anchor_equal,
                   accepted_confidence=detection["confidence"] if detection else None, **calls[-1])
        rows.append(row)
    output = dict(scope="post-confidence/NMS predictor Results supplied to unchanged production wrapper",
                  no_raw_pre_threshold_tensors=True, no_threshold_changes=True, weights_sha256=sha(weights),
                  detector_sha256=sha(wrapper), parameters=runtime["parameters"], dataset_original=selected[0]["origin"],
                  prior_prediction_path=str(saved_predictions), prior_prediction_sha256=sha(saved_predictions),
                  torch=torch.__version__, ultralytics=ultralytics.__version__, rows=rows)
    write_json(out / "b_detector_stage.json", output)
    for row in rows:
        print(row["view"], row["frame_id"], row["box_count"], row["mask_count"], row["status"])


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--root", required=True, type=Path)
    main(parser.parse_args().root.resolve(strict=True))
