"""Replay frozen CARTON-01 segmentations as three independent static bursts."""
import argparse
import csv
import hashlib
import json
from collections import Counter
from dataclasses import dataclass
from pathlib import Path
from typing import Optional

import cv2
import numpy as np


WEIGHT = "8aa5ff5112ac9912471323feaba61d3ecc955b91959233d57ba6c41857853ef6"
PREDICTIONS = "datasets/carton_predictions/real/predictions.json"
RUNTIME = "datasets/carton_predictions/real/runtime.json"
GEOMETRY = "results/geometry/geometry_config.json"
SUPPORT = "camera_history/quality_analysis/history_masks/rectification_support.npz"
VIEW_ORDER = ("A", "repeat", "B")
GATES = {"min_mask_iou": .25, "min_bbox_iou": .15, "max_center_displacement_px": 30.,
         "max_depth_difference_m": .02, "max_coast_gap_frames": 1, "max_observation_age_s": .15}
CONFIG = {
    "tracking": GATES,
    "depth": {"domain": "rectified unfiltered depth, 653x489", "range_m_inclusive": [.03, 2.0],
        "valid_fraction_denominator": "current predicted mask pixels with rectification support",
        "centroid": "arithmetic mean XYZ of supported valid depth pixels in the current mask, color optical frame"},
    "time": {"source": "geometry_reference_stamp_ns",
        "observation_age": "current frame stamp minus latest accepted source stamp",
        "track_age": "current stamp minus active track initialization stamp, null in lost/no_detection",
        "freshness_limit": "source-stamped offline replay, excluding clock/transport/inference latency"},
    "scope": "research baseline with fixed illustrative gates, on frozen predictor output",
}


def sha(path):
    out = hashlib.sha256()
    with path.open("rb") as stream:
        for block in iter(lambda: stream.read(1024 * 1024), b""):
            out.update(block)
    return out.hexdigest()


def read(path):
    return json.loads(path.read_text(encoding="utf8"))


def save(path, value):
    with path.open("x", encoding="utf8") as stream:
        json.dump(value, stream, ensure_ascii=False, indent=2, allow_nan=False)
        stream.write("\n")


def csv_save(path, rows):
    with path.open("x", newline="", encoding="utf8") as stream:
        output = csv.DictWriter(stream, fieldnames=list(rows[0]))
        output.writeheader()
        output.writerows(rows)


def png_save(path, image):
    if path.exists() or not cv2.imwrite(str(path), image):
        raise OSError(f"Could not save new image {path}")


def elapsed(later, earlier):
    return (later - earlier) / 1e9


def norm_delta(a, b):
    return float(np.linalg.norm(np.asarray(a) - np.asarray(b)))


def mask_iou(a, b):
    return float((a & b).sum() / (a | b).sum())


def bbox_iou(a, b):
    ax, ay, aw, ah = a
    bx, by, bw, bh = b
    iw = max(0, min(ax + aw, bx + bw) - max(ax, bx))
    ih = max(0, min(ay + ah, by + bh) - max(ay, by))
    return float(iw * ih / (aw * ah + bw * bh - iw * ih))


@dataclass
class Measurement:
    frame_id: str
    index: int
    stamp_ns: int
    mask: np.ndarray
    mask_center: tuple
    bbox: tuple
    depth_m: Optional[float]

    @property
    def box_center(self):
        x, y, w, h = self.bbox
        return x + w / 2, y + h / 2


def compare(current, previous):
    depth_diff = None
    if current.depth_m is not None and previous.depth_m is not None:
        depth_diff = abs(current.depth_m - previous.depth_m)
    return {
        "mask_iou": mask_iou(current.mask, previous.mask),
        "bbox_iou": bbox_iou(current.bbox, previous.bbox),
        "center_distance_px": norm_delta(current.mask_center, previous.mask_center),
        "bbox_center_distance_px": norm_delta(current.box_center, previous.box_center),
        "depth_difference_m": depth_diff,
    }


class StaticTracker:
    """Keep at most a bounded internal coast, without a public observation for a miss."""

    def __init__(self, view, gates=GATES):
        self.view, self.gates = view, gates
        self.last = None
        self.init_stamp = None
        self.track_number = 0
        self.active = False
        self.previous_stamp = None
        self.previous_index = -1

    def update(self, frame_id, index, stamp_ns, candidate):
        if index != self.previous_index + 1 or (self.previous_stamp is not None and stamp_ns <= self.previous_stamp):
            raise ValueError(f"Unordered records for {self.view}: {frame_id}")
        if candidate is not None and (candidate.frame_id, candidate.index, candidate.stamp_ns) != (frame_id, index, stamp_ns):
            raise ValueError("Candidate does not match frame")
        self.previous_stamp, self.previous_index = stamp_ns, index
        was_active, prior = self.active, self.last
        g = self.gates
        association = {}
        fresh = recovery = new_track = False
        cause = "no_detector_output"
        if self.active and (elapsed(stamp_ns, prior.stamp_ns) > g["max_observation_age_s"]
                            or index - prior.index > g["max_coast_gap_frames"] + 1):
            self.active = False
            cause = "previous_track_expired"
        if candidate is not None and self.active:
            association = compare(candidate, prior)
            association["reference_frame_id"] = prior.frame_id
            association["gap_frames"] = index - prior.index - 1
            depth_diff = association["depth_difference_m"]
            fresh = (association["mask_iou"] >= g["min_mask_iou"]
                     and association["bbox_iou"] >= g["min_bbox_iou"]
                     and association["center_distance_px"] <= g["max_center_displacement_px"]
                     and (depth_diff is None or depth_diff <= g["max_depth_difference_m"]))
            recovery = fresh and association["gap_frames"] > 0
            cause = "linked_to_last_observation" if fresh else "candidate_outside_association_gates"
        elif candidate is not None:
            self.track_number += 1
            self.init_stamp = stamp_ns
            self.active = fresh = new_track = True
            cause = "initialized" if self.track_number == 1 else "initialized_new_track"
        if fresh:
            self.last = candidate
            state = "observed"
        elif self.active and index - prior.index <= g["max_coast_gap_frames"]:
            state = "coasting"
        elif self.last is not None:
            self.active = False
            state = "lost"
            if cause == "no_detector_output":
                cause = "missing_frame_budget_exhausted"
        else:
            state = "no_detection"

        return {
            "state": state, "state_reason": cause,
            "track_id": f"{self.view}:{self.track_number}" if self.active else None,
            "fresh_observation": fresh, "track_available": self.active,
            "predicted_state": state == "coasting", "new_track": new_track,
            "same_track_recovery": recovery, "loss_event": was_active and (not self.active or new_track),
            "last_observed_frame_id": self.last.frame_id if self.last is not None else None,
            "last_observed_stamp_ns": self.last.stamp_ns if self.last is not None else None,
            "observation_age_s": elapsed(stamp_ns, self.last.stamp_ns) if self.last is not None else None,
            "track_age_s": elapsed(stamp_ns, self.init_stamp) if self.active else None,
            "association": association,
        }


def depth_metrics(mask, support, depth_m, valid_depth, k):
    inside = mask & support
    valid = inside & valid_depth
    points, supported = int(valid.sum()), int(inside.sum())
    if not points:
        return None, points, supported, (None, None, None)
    y, x = np.nonzero(valid)
    z = depth_m[valid]
    return float(np.median(z)), points, supported, (
        float(((x - k[0, 2]) * z / k[0, 0]).mean()),
        float(((y - k[1, 2]) * z / k[1, 1]).mean()),
        float(z.mean()),
    )


def stats(values):
    if not len(values):
        return None
    return {"min": float(np.min(values)), "median": float(np.median(values)), "max": float(np.max(values)),
            "q90": float(np.quantile(values, .90)), "count": len(values)}


def jitter(rows, keys, scale=1.):
    points = np.asarray([[r[k] for k in keys] for r in rows if all(r[k] is not None for k in keys)])
    if not len(points):
        return None
    center = np.median(points, axis=0)
    radius = np.linalg.norm((points - center) * scale, axis=1)
    return {"window_center": center.tolist(), "radial_deviation": stats(radius),
            "radial_rms": float(np.sqrt(np.mean(radius ** 2)))}


def fresh_runs(rows):
    runs = []
    current = 0
    for row in rows:
        if row["fresh_observation"]:
            current += 1
        elif current:
            runs.append(current)
            current = 0
    if current:
        runs.append(current)
    return runs


def summarize(rows):
    n = len(rows)
    states = {key: 0 for key in ("observed", "coasting", "lost", "no_detection")}
    states.update(Counter(r["state"] for r in rows))
    lengths = fresh_runs(rows)
    measured = [r for r in rows if r["fresh_observation"]]
    fields = ("mask_area_px", "confidence", "depth_median_m", "valid_depth_fraction",
        "adjacent_mask_iou", "adjacent_bbox_iou", "adjacent_center_displacement_px",
        "adjacent_bbox_center_displacement_px", "adjacent_depth_difference_m",
        "adjacent_visible_centroid_displacement_mm", "observation_age_s")
    return {
        "frame_count": n, "span_s": rows[-1]["time_s"],
        "detected_count": sum(r["detection_available"] for r in rows),
        "detection_availability": sum(r["detection_available"] for r in rows) / n,
        "fresh_track_availability": states["observed"] / n,
        "internal_track_availability_with_coast": (states["observed"] + states["coasting"]) / n,
        "states": states, "consecutive_fresh_runs": lengths, "longest_consecutive_fresh_run": max(lengths, default=0),
        "mask_center_jitter_px": jitter(measured, ("mask_center_x_px", "mask_center_y_px")),
        "bbox_center_jitter_px": jitter(measured, ("bbox_center_x_px", "bbox_center_y_px")),
        "visible_centroid_jitter_mm": jitter(measured, ("visible_centroid_x_m", "visible_centroid_y_m", "visible_centroid_z_m"), 1000),
        "metrics": {key: stats([row[key] for row in rows if row[key] is not None]) for key in fields},
        "loss_count": sum(r["loss_event"] for r in rows), "coast_count": states["coasting"],
        "same_track_recovery_count": sum(r["same_track_recovery"] for r in rows),
        "new_track_count": sum(r["new_track"] for r in rows),
        "gap_events": [{key: r[key] for key in ("frame_id", "time_s", "state", "state_reason",
            "last_observed_frame_id", "observation_age_s", "track_age_s", "same_track_recovery",
            "association_gap_frames", "association_mask_iou")} for r in rows if r["state"] != "observed" or r["same_track_recovery"]],
    }


def render_review(folder, rgb_path, image, row, mask, depth, valid, corners, role):
    folder.mkdir(parents=True)
    with (folder/"rgb.png").open("xb") as stream:
        stream.write(rgb_path.read_bytes())

    def title(canvas, text):
        cv2.rectangle(canvas, (5, 5), (643, 30), (0, 0, 0), cv2.FILLED)
        cv2.putText(canvas, text, (13, 24), cv2.FONT_HERSHEY_SIMPLEX, .51, (255, 255, 255), 1, cv2.LINE_AA)

    overlay = image.copy()
    if mask is not None:
        contours, _ = cv2.findContours(mask.astype(np.uint8), cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        cv2.drawContours(overlay, contours, -1, (31, 183, 255), 2, cv2.LINE_AA)
    title(overlay, f"{row['view']} {row['frame_id']}   YOLO: {'current prediction' if mask is not None else 'none'}")
    png_save(folder/"prediction_overlay.png", overlay)

    shade = np.clip((depth - .12) * (255 / .23), 0, 255).astype(np.uint8)
    depth_pic = cv2.applyColorMap(shade, cv2.COLORMAP_VIRIDIS)
    depth_pic[~valid] = 0
    title(depth_pic, "Rectified depth 0.12-0.35 m  |  unsupported/invalid: black")
    png_save(folder/"depth.png", depth_pic)

    panel = image.copy()
    pts = np.rint(corners).astype(np.int32)
    cv2.polylines(panel, [pts], True, (255, 209, 1), 2, cv2.LINE_AA)
    for i, pt in enumerate(pts):
        cv2.circle(panel, tuple(pt), 3, (255, 209, 1), -1, cv2.LINE_AA)
        cv2.putText(panel, str(i + 1), tuple(pt + (6, -5)), cv2.FONT_HERSHEY_SIMPLEX, .50, (255, 255, 255), 1, cv2.LINE_AA)
    title(panel, "Candidate visible top and corners  |  pending review")
    png_save(folder/"geometry_candidates.png", panel)

    save(folder/"rgb.json", {"version": "5.0.1", "flags": {"pending_review": True},
        "shapes": [], "imagePath": "rgb.png", "imageData": None, "imageHeight": image.shape[0], "imageWidth": image.shape[1]})
    save(folder/"geometry_candidates.json", {"status": "pending_review", "semantics": "candidate visible top only",
        "candidate_source": role, "corner_order": "cyclic top polygon",
        "points_original_rectified_xy_px": corners.tolist(), "image_path": "rgb.png"})


def reports(root, summary, count):
    def fmt(x):
        return "—" if x is None else f"{x:.3f}"

    lines = [
        "# CARTON-02 静态跟踪评估报告", "",
        "从 CARTON-01 复用三组冻结预测，核查原始图像、深度、掩码和配置哈希。权重固定，CPU 推理参数为 640、conf 0.50、IoU 0.45。三个采集片段独立初始化。", "",
        "|视点|跨度 s|检出|新观测|含短时预测的内部状态|连续新观测段|隔帧恢复|丢失|",
        "|---|---:|---:|---:|---:|---|---:|---:|",
    ]
    for view, s in summary.items():
        st = s["states"]
        lengths = " / ".join(str(x) for x in s["consecutive_fresh_runs"]) or "—"
        lines.append(f"|{view}|{s['span_s']:.3f}|{s['detected_count']}/{s['frame_count']}|{st['observed']}|"
                     f"{st['observed'] + st['coasting']}|{lengths}|{s['same_track_recovery_count']}|{s['loss_count']}|")
    lines.extend(["", "|视点|相邻掩码 IoU 中位数|相邻框 IoU 中位数|掩码中心径向偏差中位数 px|框中心径向偏差中位数 px|可见点质心径向偏差中位数 mm|深度中位数 mm|有效深度比例中位数|",
                  "|---|---:|---:|---:|---:|---:|---:|---:|"])
    for view, s in summary.items():
        m = s["metrics"]
        med = lambda name: m[name]["median"] if m[name] else None
        j = lambda name: s[name]["radial_deviation"]["median"] if s[name] else None
        d = med("depth_median_m")
        lines.append(f"|{view}|{fmt(med('adjacent_mask_iou'))}|{fmt(med('adjacent_bbox_iou'))}|"
                     f"{fmt(j('mask_center_jitter_px'))}|{fmt(j('bbox_center_jitter_px'))}|{fmt(j('visible_centroid_jitter_mm'))}|"
                     f"{fmt(d*1000 if d is not None else None)}|{fmt(med('valid_depth_fraction'))}|")
    events = summary["repeat"]["gap_events"]
    for miss in (r for r in events if r["state"] == "coasting"):
        lines.extend(["", f"repeat 帧 {miss['frame_id']} 漏检，状态为 coasting，最后观测仍为帧 {miss['last_observed_frame_id']}，"
                      f"观测年龄 {miss['observation_age_s']*1000:.1f} ms。该帧当前掩码、框、中心和深度为空。"])
    if summary["repeat"]["states"]["coasting"] and not summary["repeat"]["same_track_recovery_count"]:
        lines.append("这段实采在漏检帧结束，实测恢复情况无后续帧可评价。单帧漏检后恢复与更长缺失的失效处理已由软件测试覆盖。")
    lines.extend(["",
        "B 十帧均无冻结检测，状态始终为 no_detection，跟踪无法初始化。几何可观测性由同期 RGB-D、人工顶面候选和投影证据独立评价。"
        "因此 B 无新检测也无关联，几何精度由重投影专项和独立参照约束。",
        "",
        "关联门限为掩码 IoU≥0.25、框 IoU≥0.15、中心距离≤30 px。两帧都有深度时，深度中位数差≤20 mm。"
        "内部状态最多容许一帧漏检和 150 ms 的采集年龄。较长缺失、时间过期和新轨迹初始化由软件测试覆盖。",
        "",
        "径向抖动以段内逐分量中位数为中心。三维质心是当前掩码内有效 RGB-D 可见表面点的相机坐标均值，"
        "受掩码及边缘深度变化影响。有效深度比例的分母是落在矫正支持域的预测掩码像素。"
        "观测年龄使用离线采集时间戳，部署时延仍需独立测量。",
        "",
        "逐帧表包含掩码面积、置信度、深度、中心、邻帧框和掩码 IoU、质心及关联事件。"
        "真实分割真值待人工复核。当前证据只覆盖每段约 0.6 s 的静态可用性与描述性稳定性。"
        "动态跟踪准确率、长时连续性及完整物体 6D 位姿精度尚无验证数据。",
    ])
    out = root/"reports"
    out.mkdir(exist_ok=True)
    with (out/"CARTON-02_静态跟踪评估报告.md").open("x", encoding="utf8") as stream:
        stream.write("\n".join(lines) + "\n")
    with (out/"CARTON-02_人工标注待复核清单.md").open("x", encoding="utf8") as stream:
        stream.write(f"""# CARTON-02 人工标注待复核清单

{count} 帧复核包覆盖 A、repeat、B 每组 10 帧，全部标记 pending_review。入口为 annotations/manual_review/index.csv。

每帧有原尺寸 RGB、预测轮廓、固定色阶深度、可见顶面及角点候选图、候选来源和 LabelMe 空模板。
候选顶面源于各视点首帧标点，沿用至组内其余帧，待逐帧复核。
repeat 角点参照 A 位置手选。预测叠加和几何候选分别显示，LabelMe 文件内无自动写入的真值形状。

在 LabelMe 打开 rgb.json 后可分别标注可见 carton 轮廓、可见顶面、可辨角点和边界，
并登记每片遮挡、出画或存疑边界。将复核结果另存版本，记录复核者、规范、日期及图像哈希。
当前可报告模型输出连续性和几何候选。真实分割准确率、召回率和 IoU 待人工 GT。
""")


def main(root, prior):
    if not root.name.startswith("CARTON-02_") or root == prior:
        raise ValueError("Use a separate CARTON-02 version")
    dest, review = root/"results/tracking", root/"annotations/manual_review"
    if dest.exists() or review.exists():
        raise FileExistsError("Tracking/review output already exists, select a new version")
    manifests = read(prior/"carton_experiment_manifest.json")["files"]
    sources = {}

    def source(base, relative, expected=None):
        path = (base/relative).resolve(strict=True)
        if base not in path.parents:
            raise ValueError(f"Source escaped verified root {path}")
        if base == prior:
            declared = manifests[relative]
            if expected is not None and expected != declared:
                raise ValueError(f"Source indices disagree {relative}")
            expected = declared
        if path not in sources:
            sources[path] = sha(path)
        if expected is not None and sources[path] != expected:
            raise ValueError(f"Source hash mismatch {path}")
        return path

    prior_manifest = prior/"carton_experiment_manifest.json"
    prior_hash = sha(prior_manifest)
    if f"{prior_hash}  carton_experiment_manifest.json" not in (prior/"SHA256SUMS").read_text().splitlines():
        raise ValueError("CARTON-01 manifest checksum mismatch")
    predpath, runtime = source(prior, PREDICTIONS), read(source(prior, RUNTIME))
    expected = {"imgsz": 640, "conf": .5, "iou": .45, "device": "cpu", "target_class": "carton"}
    if runtime["weights_sha256"] != WEIGHT or {k: runtime["parameters"][k] for k in expected} != expected:
        raise ValueError("Frozen detector identity/configuration mismatch")
    weights = Path(runtime["weights_path"]).resolve(strict=True)
    source(weights.parent, weights.name, WEIGHT)
    with np.load(source(prior.parent.parent, SUPPORT), allow_pickle=False) as arrays:
        support = arrays["depth_support_mask"]
    if support.shape != (489, 653) or int(support.sum()) != 307200:
        raise ValueError("Unexpected rectification support")
    geom_path = source(prior, GEOMETRY)
    geometry = read(geom_path)
    corners = {view: (np.asarray(geometry["views"][view]["corners_xy"], dtype=float),
                      f"{geom_path} {view} first frame; candidate reused within static burst") for view in ("A", "B")}
    corners["repeat"] = (np.array([[293., 183.], [411., 239.], [394., 272.], [272., 216.]]),
                         "CARTON-02 visual reading of enlarged repeat frame zero, informed by A corner location")
    predictions = read(predpath)
    if len(predictions) != 30 or len({p["sample_id"] for p in predictions}) != 30:
        raise ValueError("Expected 30 distinct frozen predictions")
    dest.mkdir(parents=True)
    review.mkdir(parents=True)
    summaries, all_rows, review_rows = {}, [], []
    for view in VIEW_ORDER:
        selected = sorted((p for p in predictions if p["burst"].split("_", 1)[0] == view), key=lambda p: p["frame_id"])
        if len(selected) != 10 or len({p["burst"] for p in selected}) != 1:
            raise ValueError(f"Unexpected view group {view}")
        tracker = StaticTracker(view)
        previous, previous_centroid = None, None
        rows = []
        for index, p in enumerate(selected):
            if p["yolo_weights_sha256"] != WEIGHT or int(p["frame_id"]) != index:
                raise ValueError("Unexpected source model or frame order")
            rgb_path = source(prior, p["rgb_path"], p["input_sha256"])
            depth_path = source(prior, p["depth_path"], p["origin"]["depth_rectified_unfiltered.npy"]["sha256"])
            metadata_path = source(prior, str(Path(p["rgb_path"]).with_name("metadata.json")))
            if sources[rgb_path] != p["origin"]["rgb.png"]["sha256"]:
                raise ValueError("Original RGB and prediction input disagree")
            m = read(metadata_path)
            stamp = int(m["geometry_reference_stamp_ns"])
            first_stamp = stamp if index == 0 else first_stamp
            k = np.asarray(m["geometry"]["K"], dtype=np.float64)
            image = cv2.imread(str(rgb_path), cv2.IMREAD_COLOR)
            counts = np.load(depth_path, allow_pickle=False)
            scale = float(m["geometry"]["depth_scale_m_per_unit"])
            if image is None or image.shape[:2] != support.shape or counts.shape != support.shape:
                raise ValueError("Unexpected RGB-D grid")
            if scale != float(p["depth_scale_m"]) or counts.dtype != np.uint16:
                raise ValueError("Unexpected depth dtype or scale")
            depth = counts.astype(np.float64) * scale
            lo, hi = CONFIG["depth"]["range_m_inclusive"]
            valid = support & np.isfinite(depth) & (depth >= lo) & (depth <= hi)
            predicted_path = p["predicted_mask_path"]
            detected = p["status"] == "detected"
            if detected != bool(predicted_path):
                raise ValueError("Detector outcome and mask file disagree")
            mask = measurement = depth_median = None
            centroid = (None, None, None)
            points = supported = 0
            if detected:
                mask_path = source(prior, predicted_path)
                mask = np.load(mask_path, allow_pickle=False)
                if mask.dtype != bool or mask.shape != support.shape or int(mask.sum()) != p["mask_pixels"]:
                    raise ValueError("Invalid frozen predicted mask")
                ys, xs = np.nonzero(mask)
                depth_median, points, supported, centroid = depth_metrics(mask, support, depth, valid, k)
                measurement = Measurement(p["frame_id"], index, stamp, mask, (float(xs.mean()), float(ys.mean())),
                                          tuple(p["bbox_xywh"]), depth_median)
            tracked = tracker.update(p["frame_id"], index, stamp, measurement)
            assoc = tracked.pop("association")
            fresh = tracked["fresh_observation"]
            adj = compare(measurement, previous) if fresh and previous is not None and not tracked["new_track"] else {}
            d3 = 1000 * norm_delta(centroid, previous_centroid) if adj and centroid[0] is not None and previous_centroid[0] is not None else None
            previous, previous_centroid = (measurement, centroid) if fresh else (None, None)
            cx, cy = measurement.mask_center if fresh else (None, None)
            bx, by = measurement.box_center if fresh else (None, None)
            fx, fy, fw, fh = measurement.bbox if fresh else (None, None, None, None)
            ux, uy, uz = centroid if fresh else (None, None, None)
            row = {
                "view": view, "burst": p["burst"], "frame_id": p["frame_id"],
                "time_s": elapsed(stamp, first_stamp), "stamp_ns": stamp,
                "historical_rgb_stamp_age_at_receive_ns": m["source_stamp_age_at_receive_ns"]["rgb"],
                "historical_depth_stamp_age_at_receive_ns": m["source_stamp_age_at_receive_ns"]["depth"],
                "detection_available": detected, **tracked,
                "confidence": p["confidence"] if fresh else None, "mask_area_px": p["mask_pixels"] if fresh else None,
                "mask_center_x_px": cx, "mask_center_y_px": cy, "bbox_center_x_px": bx, "bbox_center_y_px": by,
                "bbox_x_px": fx, "bbox_y_px": fy, "bbox_w_px": fw, "bbox_h_px": fh,
                "adjacent_mask_iou": adj.get("mask_iou"), "adjacent_bbox_iou": adj.get("bbox_iou"),
                "adjacent_center_displacement_px": adj.get("center_distance_px"),
                "adjacent_bbox_center_displacement_px": adj.get("bbox_center_distance_px"),
                "adjacent_depth_difference_m": adj.get("depth_difference_m"),
                "adjacent_visible_centroid_displacement_mm": d3,
                "association_reference_frame_id": assoc.get("reference_frame_id"),
                "association_gap_frames": assoc.get("gap_frames"), "association_mask_iou": assoc.get("mask_iou"),
                "association_bbox_iou": assoc.get("bbox_iou"), "association_center_displacement_px": assoc.get("center_distance_px"),
                "association_depth_difference_m": assoc.get("depth_difference_m"),
                "depth_median_m": depth_median if fresh else None, "valid_depth_count": points if fresh else None,
                "support_mask_pixel_count": supported if fresh else None,
                "valid_depth_fraction": points / supported if fresh and supported else None,
                "visible_centroid_x_m": ux, "visible_centroid_y_m": uy, "visible_centroid_z_m": uz,
                "rgb_input_path": str(rgb_path), "rgb_input_sha256": sources[rgb_path],
                "depth_input_path": str(depth_path), "depth_input_sha256": sources[depth_path],
                "metadata_input_path": str(metadata_path), "metadata_input_sha256": sources[metadata_path],
                "detector_prediction_mask_path": str(mask_path) if detected else None,
                "observed_mask_path": str(mask_path) if fresh else None,
                "observed_mask_sha256": sources[mask_path] if fresh else None,
            }
            rows.append(row)
            folder = review/view/p["frame_id"]
            pts, role = corners[view]
            render_review(folder, rgb_path, image, row, mask, depth, valid, pts, role)
            names = {"rgb_path": "rgb.png", "prediction_overlay_path": "prediction_overlay.png",
                     "depth_path": "depth.png", "geometry_overlay_path": "geometry_candidates.png",
                     "visible_top_corner_candidate_path": "geometry_candidates.json", "labelme_template_path": "rgb.json"}
            review_rows.append({"view": view, "burst": p["burst"], "frame_id": p["frame_id"],
                "annotation_status": "pending_review", **{key: str((folder/name).relative_to(root)) for key, name in names.items()},
                "rgb_input_sha256": sources[rgb_path], "depth_input_sha256": sources[depth_path],
                "prior_prediction_file": str(predpath), "source_metadata": str(metadata_path)})
        summaries[view] = summarize(rows)
        all_rows.extend(rows)
    csv_save(dest/"frame_metrics.csv", all_rows)
    csv_save(review/"index.csv", review_rows)
    save(dest/"config.json", CONFIG)
    save(dest/"summary.json", {"bursts": summaries, "policy": CONFIG, "real_semantic_ground_truth": False})
    failure = root/"results/failure_cases/static_tracking_failures.json"
    failure.parent.mkdir(parents=True, exist_ok=True)
    save(failure, {
        "B": {"state": "no_detection", "semantic_misses": summaries["B"]["frame_count"],
              "initialized": False, "scope": "frozen accepted YOLO prediction absent; geometric evidence evaluated separately",
              "frames": summaries["B"]["gap_events"]},
        "repeat": {"gap_events": summaries["repeat"]["gap_events"],
                   "recovery_count_observed": summaries["repeat"]["same_track_recovery_count"],
                   "end_censors_tracking_recovery": all_rows[19]["state"] == "coasting"},
    })
    reports(root, summaries, len(review_rows))
    sources[prior_manifest] = prior_hash
    sources[prior/"SHA256SUMS"] = sha(prior/"SHA256SUMS")
    here = Path(__file__).resolve()
    sources[here] = sha(here)
    for path, digest in sources.items():
        if sha(path) != digest:
            raise ValueError(f"Historical input changed during replay {path}")
    outputs = [*sorted(dest.rglob("*")), *sorted(review.rglob("*")), root/"reports/CARTON-02_静态跟踪评估报告.md",
               root/"reports/CARTON-02_人工标注待复核清单.md", failure]
    save(root/"carton02_tracking_manifest.json", {
        "kind": "three independent offline static bursts", "source_version": str(prior), "model_sha256": WEIGHT,
        "inference_reran": False, "dynamic_experiment_ran": False, "real_semantic_ground_truth": False,
        "sources": {str(path): digest for path, digest in sources.items()},
        "outputs": {str(path.relative_to(root)): sha(path) for path in outputs if path.is_file()},
    })
    print(json.dumps({"frames": len(all_rows), "state_counts": {k: v["states"] for k, v in summaries.items()},
                      "annotation_review_pending": len(review_rows)}, ensure_ascii=False))


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--root", required=True, type=Path)
    parser.add_argument("--prior", required=True, type=Path)
    cli = parser.parse_args()
    cv2.setNumThreads(1)
    main(cli.root.resolve(strict=True), cli.prior.resolve(strict=True))
