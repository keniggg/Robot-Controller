#!/usr/bin/env python3
"""Analyze closed bags and a recorded video without any ROS node or device I/O."""

import argparse
from collections import Counter, defaultdict
import itertools
import json
import math
from pathlib import Path

import cv2
import numpy as np
import rosbag
from scipy.optimize import minimize_scalar
from scipy.signal import find_peaks, savgol_filter


MAINTENANCE = Path("/home/zhuyupei/ssd_data/实验记录/Robot-Controller/maintenance")
DEFAULT_RUNS = (
    MAINTENANCE / "pregrasp_quiesce_live_20261125/observation_settle_audit/observation_settle.json",
    MAINTENANCE / "observation_slow_grasp_20261125t052433234832z/settle_audit/live_comparison.json",
)
DEFAULT_VIDEO = Path("/home/zhuyupei/Videos/cc0fcc7248a80ea1cd2b937e2b1061c4.mp4")
PHONE_REGIONS = {
    "fixed_base": [(720, 380, 855, 515), (818, 520, 880, 592)],
    "static_background": [(24, 190, 325, 410), (805, 2, 1180, 149), (1040, 300, 1200, 396)],
    "rigid_front_camera": [(359, 159, 488, 250)],
    "gripper": [(548, 421, 637, 560)],
    "upper_support_link": [(708, 120, 826, 249)],
    "static_desk": [(80, 392, 454, 463), (355, 453, 469, 566)],
}


def time_seconds(stamps, zero):
    return (np.array(stamps, dtype=np.int64) - zero) * 1e-9


def interval_stats(t):
    local = t - t[0]
    index = np.arange(len(t))
    slope, intercept = np.polyfit(index, local, 1)
    residual = local - (index * slope + intercept)
    return {
        "samples": len(t),
        "interval_ms_min_p05_median_p95_max": np.percentile(np.diff(t) * 1000, [0, 5, 50, 95, 100]).tolist(),
        "fitted_rate_hz": 1 / slope,
        "timestamp_residual_sd_ms": float(np.std(residual) * 1000),
    }


def sinusoidal_r2(t, y, frequency):
    phase = 2 * math.pi * frequency * (t - t[0])
    return phase_r2(phase, y)


def phase_r2(phase, y):
    design = np.column_stack([np.ones(len(phase)), np.cos(phase), np.sin(phase)])
    error = y - design @ np.linalg.lstsq(design, y, rcond=None)[0]
    var = np.sum((y - y.mean(axis=0)) ** 2)
    return float(1 - np.sum(error ** 2) / var)


def fit_peaks(score, low, high, step, count=8):
    grid = np.arange(low, high, step)
    values = np.array([score(f) for f in grid])
    indexes = sorted(find_peaks(values)[0], key=lambda i: values[i], reverse=True)[:count]
    fits = [minimize_scalar(lambda f: -score(f), bounds=(grid[i] - 2 * step, grid[i] + 2 * step),
                            method="bounded") for i in indexes]
    return sorted(({"frequency_hz": float(f.x), "r2": float(-f.fun)} for f in fits),
                  key=lambda f: f["r2"], reverse=True)


def feature_displacements(reference, image, anchors, window, levels, consistency_limit):
    target, forward, _ = cv2.calcOpticalFlowPyrLK(reference, image, anchors, None, winSize=window,
                                                 maxLevel=levels)
    original, reverse, _ = cv2.calcOpticalFlowPyrLK(image, reference, target, None, winSize=window,
                                                    maxLevel=levels)
    checked = (forward.ravel().astype(bool) & reverse.ravel().astype(bool) &
               (np.linalg.norm((original - anchors).reshape(-1, 2), axis=-1) < consistency_limit))
    return (target - anchors).reshape(-1, 2), checked


def plotless_camera_analysis(images, measured, zero, end):
    reference = None
    rows = []
    for stamp, image in images:
        if reference is None:
            reference = image.copy()
            anchors = cv2.goodFeaturesToTrack(reference, 200, .005, 7)
        displacement, checked = feature_displacements(reference, image, anchors, (17, 17), 3, .75)
        if checked.sum() < 8:
            continue
        even = np.arange(len(checked)) % 2 == 0
        medians = [np.median(displacement[mask], axis=0) for mask in
                   (checked, checked & even, checked & ~even)]
        rows.append((stamp, medians, int(checked.sum())))
    if len(rows) < 8:
        return {"usable_samples": len(rows), "fitted": False}
    camera_stamps = time_seconds([r[0] for r in rows], zero)
    camera_groups = np.array([r[1] for r in rows]).transpose(1, 0, 2)
    clipped = [(t, q) for t, q in measured if rows[0][0] <= t <= rows[-1][0]]
    encoder_stamps = time_seconds([t for t, _ in clipped], zero)
    encoder = np.array([q[4] for _, q in clipped])

    def camera(frequency, group=0):
        return sinusoidal_r2(camera_stamps, camera_groups[group], frequency)

    def joint(frequency):
        return sinusoidal_r2(encoder_stamps, encoder, frequency)

    common = fit_peaks(lambda f: (camera(f) + joint(f)) / 2, .15, 30., .006)
    for row in common:
        f = row["frequency_hz"]
        row.update(encoder_r2=joint(f), camera_r2=camera(f), camera_even_r2=camera(f, 1),
                   camera_odd_r2=camera(f, 2))
    return {
        "fitted": True,
        "usable_samples": len(rows),
        "overlap_encoder_samples": len(clipped),
        "source_stamps_ns": [r[0] for r in rows],
        "first_image_after_rejection_sec": (rows[0][0] - end) * 1e-9,
        "camera_source_cadence": interval_stats(camera_stamps),
        "initial_corners": len(anchors),
        "median_retained_corners": float(np.median([r[2] for r in rows])),
        "image_xy_peak_to_peak_px": np.ptp(camera_groups[0], axis=0).tolist(),
        "image_split_xy_correlations": [float(np.corrcoef(*camera_groups[1:, :, axis])[0, 1])
                                        for axis in range(2)],
        "camera_only_fits": fit_peaks(camera, .2, 15., .004),
        "camera_encoder_equal_weight_fits": common,
        "fixed_frequency_camera_and_encoder_r2": {
            str(f): [camera(f), joint(f)] for f in (1.75, 1.785, 6.75, 8.23, 8.27, 8.33333, 21.75, 21.77)
        },
    }


def settle_run(summary):
    document = json.loads(summary.read_text())
    record = Path(document["record"])
    arrival = document.get("observation_arrival")
    if arrival:
        start, end = arrival["start_ns"], arrival["end_ns"]
    else:
        start, end = document["arm_result"]["stamp_ns"], document["settle_diagnostic"]["stamp_ns"]
    streams = defaultdict(list)
    with (record / "quiesce_trace.jsonl").open() as trace:
        for line in trace:
            row = json.loads(line)
            if row["kind"] in ("transmitted", "measured"):
                streams[row["kind"]].append((row["stamp_ns"], tuple(row["words"])))
    commits = streams["transmitted"]
    replies = streams["measured"]
    selected_commits = [(t, q) for t, q in commits if start <= t <= end]
    selected_replies = [(t, q) for t, q in replies if start <= t <= end]
    commit_stamps = time_seconds([t for t, _ in commits], start)
    reply_stamps = time_seconds([t for t, _ in selected_replies], start)
    tx_cadence = interval_stats(time_seconds([t for t, _ in selected_commits], start))
    rx_cadence = interval_stats(reply_stamps)
    fitted_alias = abs(rx_cadence["fitted_rate_hz"] - tx_cadence["fitted_rate_hz"])
    j5 = np.array([q[4] for _, q in selected_replies])
    preceding = np.searchsorted(commit_stamps, reply_stamps) - 1
    fractional_phase = ((reply_stamps - commit_stamps[preceding]) /
                        (commit_stamps[preceding + 1] - commit_stamps[preceding]))

    def encoder_score(frequency):
        return sinusoidal_r2(reply_stamps, j5, frequency)

    hold_windows = []
    terminal_hold = None
    for words, group in itertools.groupby(commits, key=lambda x: x[1]):
        times = [t for t, _ in group]
        if times[-1] - times[0] < 800_000_000:
            continue
        samples = [q for t, q in replies if times[0] <= t <= times[-1]]
        window = {
            "start_rel_action_result_sec": (times[0] - start) * 1e-9,
            "end_rel_action_result_sec": (times[-1] - start) * 1e-9,
            "duration_sec": (times[-1] - times[0]) * 1e-9,
            "sdk_position_words": list(words),
            "sdk_cadence": interval_stats(time_seconds(times, start)),
            "feedback_samples": len(samples),
            "feedback_peak_to_peak_counts": np.ptp(samples, axis=0).tolist(),
        }
        hold_windows.append(window)
        if times[0] <= end <= times[-1]:
            terminal_hold = times[-1]
    assert terminal_hold is not None, "settle rejection is outside the identical-position SDK hold"
    images = []
    diagnostics = Counter()
    raw_stamps = []
    camera_inside_settle = 0
    state_positions = []
    topics = ["/supervisor/camera/color/image_raw", "/alicia_d/sdk_diagnostics", "/alicia_controller/state"]
    with rosbag.Bag(str(record / "keyframes.bag"), "r") as bag:
        for topic, message, _ in bag.read_messages(topics=topics):
            stamp = message.header.stamp.to_nsec()
            if topic == "/alicia_d/sdk_diagnostics":
                for status in message.status:
                    fields = {pair.key: pair.value for pair in status.values
                              if pair.key in ("command_function_hex", "timestamp_kind", "transport")}
                    if fields.get("command_function_hex") == "06 00":
                        diagnostics[(fields.get("timestamp_kind"), fields.get("transport"))] += 1
                        if start <= stamp <= end:
                            raw_stamps.append(stamp)
            elif topic == "/alicia_controller/state" and start <= stamp <= end:
                state_positions.append(list(message.desired.positions))
            elif topic == "/supervisor/camera/color/image_raw":
                if start <= stamp <= end:
                    camera_inside_settle += 1
                if end <= stamp <= terminal_hold:
                    assert message.encoding == "bgr8"
                    img = (np.frombuffer(message.data, np.uint8).reshape(message.height, message.step)
                           [:, :3 * message.width].reshape(message.height, message.width, 3))
                    images.append((stamp, cv2.cvtColor(img, cv2.COLOR_BGR2GRAY)))
    return {
        "summary": str(summary),
        "record": str(record),
        "settle_window_source_ns": [start, end],
        "sdk_host_commit_cadence": tx_cadence,
        "accepted_encoder_cadence": rx_cadence,
        "raw_joint_parser_cadence": interval_stats(time_seconds(raw_stamps, start)),
        "raw_joint_diagnostic_provenance": [{"count": count, "timestamp_kind": key[0], "transport": key[1]}
                                            for key, count in diagnostics.items()],
        "controller_desired_positions_samples": len(state_positions),
        "controller_desired_positions_peak_to_peak_rad": np.ptp(state_positions, axis=0).tolist(),
        "predicted_alias_of_exact_tx_rate_hz": fitted_alias,
        "exact_tx_phase_fit_r2": phase_r2(2 * np.pi * fractional_phase, j5),
        "exact_tx_alias_sinusoid_r2": encoder_score(fitted_alias),
        "encoder_below_nyquist_best_fits": fit_peaks(encoder_score, .15, 5., .005),
        "encoder_alias_family_fits": fit_peaks(encoder_score, .15, 30., .005),
        "identical_sdk_position_hold_windows": hold_windows,
        "camera_source_samples_inside_settle": camera_inside_settle,
        "post_rejection_camera_fit": plotless_camera_analysis(images, replies, start, end),
    }


def phone_video_analysis(path):
    video = cv2.VideoCapture(str(path))
    ok, image = video.read()
    if not ok:
        raise ValueError("Could not decode submitted video " + str(path))
    assert image.shape[:2] == (720, 1280), "ROI coordinates are bound to original image resolution"
    reference = cv2.cvtColor(image, cv2.COLOR_BGR2GRAY)
    corners = {}
    for label, rectangles in PHONE_REGIONS.items():
        mask = np.zeros(reference.shape, dtype=np.uint8)
        for left, top, right, bottom in rectangles:
            mask[top:bottom, left:right] = 255
        corners[label] = cv2.goodFeaturesToTrack(reference, 100, .007, 6, mask=mask)
    rows = []
    while True:
        ok, image = video.read()
        if not ok:
            break
        t = video.get(cv2.CAP_PROP_POS_MSEC) / 1000
        gray = cv2.cvtColor(image, cv2.COLOR_BGR2GRAY)
        values = {}
        for label, anchors in corners.items():
            displacement, mask = feature_displacements(reference, gray, anchors, (21, 21), 3, .8)
            values[label] = (np.median(displacement[mask], axis=0) if mask.sum() >= 4
                             else np.full((2,), np.nan), int(mask.sum()))
        rows.append((t, values))
    times = np.array([t for t, _ in rows])
    assert len(times) > 41 and np.all(np.diff(times) > 0) and np.ptp(times) > 3
    fixed_base = np.array([r["fixed_base"][0] for _, r in rows])
    static_desk = np.array([r["static_desk"][0] for _, r in rows])
    analysis = {}
    for label, roi in PHONE_REGIONS.items():
        source = np.array([r[label][0] for _, r in rows])
        reg = static_desk if label in ("fixed_base", "static_background") else fixed_base
        displacement = source - reg
        valid = np.isfinite(displacement).all(axis=1)
        y = displacement[valid]
        t = times[valid]
        if len(y) < 41:
            continue
        y = y - savgol_filter(y, 41, 2, axis=0)

        def score(frequency):
            return sinusoidal_r2(t, y, frequency)

        result = {
            "roi": roi,
            "usable_frames": len(t),
            "initial_corners": len(corners[label]),
            "median_accepted_corners": float(np.median([r[label][1] for _, r in rows])),
            "best_fits": fit_peaks(score, .3, 14.2, .012),
            "fixed_frequency_r2": {str(f): score(f) for f in (1.78, 7.2, 8.23, 8.25, 8.33333)},
        }
        if label == "gripper":
            # Refit predetermined halves with the same full-record smoothing.
            intervals = [t <= (t[0] + t[-1]) / 2, t > (t[0] + t[-1]) / 2]
            result["half_clip_sensitivity"] = [
                {"start_sec": float(t[m][0]), "end_sec": float(t[m][-1]), "fits": fit_peaks(
                    lambda f: sinusoidal_r2(t[m], y[m], f), .3, 14.2, .012, 4)}
                for m in intervals
            ]
        analysis[label] = result
    return {"source": str(path), "container_avg_fps": video.get(cv2.CAP_PROP_FPS),
            "timestamp_range_sec": [float(times[0]), float(times[-1])],
            "timestamp_cadence": interval_stats(times),
            "reference_frame_excluded": True, "per_region_tracking": analysis}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--summary", type=Path, action="append", help="Override default run summary JSONs")
    parser.add_argument("--video", type=Path, default=DEFAULT_VIDEO)
    parser.add_argument("--json", type=Path, help="Exclusive-create evidence output. Defaults to stdout.")
    args = parser.parse_args()
    # The analysis machine need not provide a working ROS master or any attached peripheral.
    cv2.setNumThreads(1)
    result = {"runs": [settle_run(p) for p in (args.summary or DEFAULT_RUNS)],
              "phone_video": phone_video_analysis(args.video),
              "limitations": [
                  "Bag host commits and parsed joint timestamps are not device acquisition clocks.",
                  "Post-rejection camera frames support frequency comparison only during unchanged position holds.",
                  "RGB and encoder sampling each admit aliases; phone video has no ROS synchronization.",
                  "Static visual ROI controls reject dominant matching frequency in camera drift, not every optical artifact.",
                  "Periodicity and matching frequency do not identify mechanical or firmware root cause."
              ]}
    data = json.dumps(result, ensure_ascii=False, allow_nan=False, indent=2) + "\n"
    if args.json is None:
        print(data, end="")
    else:
        with args.json.open("x") as output:
            output.write(data)


if __name__ == "__main__":
    main()
