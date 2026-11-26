"""Sanity checks with generated textured plates; no archived target or supervision."""
import json
from pathlib import Path

import cv2
import numpy as np

from tracking_algorithms import TrackerSuite

config_file = Path(__file__).with_name("tracking_frozen.json")
if not config_file.is_file():
    config_file = Path(__file__).resolve().parent.parent / "configs" / "tracking_frozen.json"
CFG = json.loads(config_file.read_text(encoding="utf-8"))
WIDTH, HEIGHT = 144, 112
I = dict(fx=140., fy=140., cx=72., cy=56., width=WIDTH, height=HEIGHT, depth_unit="m")
R = np.eye(3).tolist()


def frame(step, detected, x=0.):
    t = round(.002 * step, 9)
    return dict(frame_id=step, source_step=step, source_time_s=t, delivery_step=step, delivery_time_s=t,
                regular_sample=True, prediction_valid=detected, detection_scheduled=True,
                camera_intrinsics=I,
                camera_pose=dict(position_m=[x, 0., 0.], R_world_from_optical=R, optical_axes="x right y down z forward"))


rng = np.random.default_rng(75)
mask = np.zeros((HEIGHT, WIDTH), dtype=bool)
mask[30:83, 36:104] = True
gray = np.zeros_like(mask, dtype=np.uint8)
gray[mask] = rng.integers(20, 235, mask.sum(), dtype=np.uint8)
gray = cv2.GaussianBlur(gray, (3, 3), 0)
img = cv2.cvtColor(gray, cv2.COLOR_GRAY2BGR)
z = np.full(mask.shape, .5, dtype=np.float32)
support = np.ones_like(mask)
x = .0125
# +Camera X makes a stationary surface shift −3.5 px.
shift = np.array([[1., 0., -3.5], [0., 1., 0.]])
translated = cv2.warpAffine(img, shift, (WIDTH, HEIGHT))
tracker = TrackerSuite(CFG)
start = tracker.step(frame(0, True), img, z, support, mask)
assert all(v[0]["detector_valid"] and v[0]["visual_valid"] and not v[0]["tracker_valid"] for v in start.values())
next_rows = tracker.step(frame(33, False, x), translated, z, support, None)
for method in ("V1", "V2"):
    status, out = next_rows[method]
    assert status["tracker_valid"] and not status["detector_valid"], status
    assert status["evidence_source_step"] == 33 and status["last_detector_success_time_s"] == 0.
    assert abs(status["mask_center_uv"][0] - (start[method][0]["mask_center_uv"][0] - 3.5)) < 2.
assert next_rows["V0"][0]["evidence_source_step"] == 0
# A current depth jump does not remove texture. It does invalidate the static world hypothesis.
moved_depth = z + .065
next_rows = tracker.step(frame(66, False, x), translated, moved_depth, support, None)
assert next_rows["V1"][0]["tracker_valid"], next_rows["V1"][0]
assert next_rows["V2"][0]["visual_reject_reason"] == "static_world_hypothesis_inconsistent", next_rows["V2"][0]
assert next_rows["V2"][1] is None and not next_rows["V2"][0]["visual_valid"]
assert next_rows["V2"][0]["evidence_source_step"] == 33
assert next_rows["V2"][0]["diagnostics"]["rejected_proposal_stage"] == "rgb_affine_before_rgbd_gate"
assert tracker.rejected_proposals["V1"] is None and tracker.rejected_proposals["V2"].any()
still = tracker.step(frame(100, False, x), translated, z, support, None)
assert still["V2"][0]["visual_reject_reason"] == "awaiting_reinitialization"
assert tracker.rejected_proposals == {"V1": None, "V2": None}
stale = tracker.step(frame(101, False, x), translated, z, support, None)
assert stale["V0"][0]["visual_reject_reason"] == "detector_source_expired" and stale["V0"][1] is not None
try:
    tracker.step(frame(101, False, x), translated, z, support, None)
except ValueError:
    pass
else:
    raise AssertionError("duplicate frame accepted")
print("PASS: real detection seed; translated stationary surface; V0 causal age; V2 moving-depth rejection and diagnostic isolation; fail-closed; duplicate rejection")
