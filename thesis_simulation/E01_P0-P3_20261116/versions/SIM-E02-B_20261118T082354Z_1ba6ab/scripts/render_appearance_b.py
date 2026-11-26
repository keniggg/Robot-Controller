"""Render frozen SIM-E02-B physical states with one material-only support variation."""
import argparse
from datetime import datetime, timezone
import os
from pathlib import Path
import sys

import numpy as np

from vision_e02b import check_root

DATA = Path("datasets/SIM_E02_B")
MODEL = Path("models/SIM_E02_B/carton_proxy/model.xml")
CONFIG = Path("configs/p2_formal_appearance.json")
TRIALS = ("view_a_01", "view_a_02", "view_clip_01", "view_contact_01")


def claim(root):
    import vision_e02b as vision

    old, _ = vision.source_perception(root)
    pilot = root / "results/SIM_E02_B/vision/pilot_appearance/pilot_appearance_screen.json"
    screen = vision.load(pilot)
    suited = [x for x in screen["rows"] if x["name"] == "matte_black"]
    baseline = [x for x in screen["rows"] if x["name"] == "original"]
    if not all(r["actual_prediction"] and r["gt_iou_evaluation_only"] >= .5 for r in suited):
        raise ValueError("Appearance pilot did not justify matte black")
    if any(r["actual_prediction"] for r in baseline) or len(suited) != 4 or len(baseline) != 4:
        raise ValueError("Appearance-paired sentinel result incomplete")
    old.write_json(root/CONFIG, {
        "version": 1, "frozen_utc": datetime.now(timezone.utc).isoformat(),
        "geometry": "identical opaque physical collider for support and arm/camera/target",
        "experimental_change_only": "support geom RGBA rendering property, grayscale matte black instead of original translucent gray",
        "fixed_camera_mount_changed": False, "same_intrinsics": True,
        "no_rgb_pixel_edits": True, "no_yolo_threshold_change": True,
        "physical_source_states_unchanged": True,
        "reference_state_scope": "SIM-E02-B formal guarded physical trial sample states, matching step/time",
        "target_and_texture_unchanged": True, "geom_name": "detected_support_plane",
        "support_rgba": [0.,0.,0.,1.], "formal_trial_groups": list(TRIALS),
        "pilot_evidence_path": str(pilot.relative_to(root)), "pilot_evidence_sha256": old.file_sha256(pilot),
    })


def render(root, trial):
    import vision_e02b as vision

    camera_reference = vision.load(root/CONFIG)
    case = root/DATA/"physics_truth"/trial/"summary.json"
    observed = vision.load(case)
    if observed.get("failure") is not None or observed["actual_mj_step_count"] <= 0:
        raise ValueError(f"Require guard-passed physical source for formal appearance {trial}")
    os.environ.update(MUJOCO_GL="egl", PYOPENGL_PLATFORM="egl", LIBGL_ALWAYS_SOFTWARE="1")
    os.environ.setdefault("LP_NUM_THREADS","1")
    vendor = root.parent.parent/"project/vendor"
    sys.path[:0] = [str(vendor/"pyopengl_3_1_7"),str(vendor/"mujoco-3.2.3")]
    import cv2
    import mujoco as mj
    import render_scene_b as base
    if mj.__version__ != "3.2.3":
        raise ValueError("Same pinned MuJoCo backend required")
    cv2.setNumThreads(1)
    original, _ = vision.source_perception(root)
    digest = original.file_sha256(root/CONFIG)
    geom = camera_reference["geom_name"]
    color = camera_reference["support_rgba"]
    if geom != "detected_support_plane" or color != [0.,0.,0.,1.] or trial not in camera_reference["formal_trial_groups"]:
        raise ValueError("Unsupported formal appearance configuration")

    class MatteCapture(base.Capture):
        def __init__(self,mj,model,data,cv2):
            self.old_rgba = model.geom_rgba[model.geom(geom).id].copy()
            model.geom_rgba[model.geom(geom).id] = color
            self.new_rgba = model.geom_rgba[model.geom(geom).id].copy()
            super().__init__(mj,model,data,cv2)

        def capture(self):
            rgb, depth, global_rgb, projected, visible, metadata = super().capture()
            return rgb, depth, global_rgb, projected, visible, {
                **metadata, "appearance_condition": "assumed_matte_black_support",
                "appearance_config_path": str(CONFIG), "appearance_config_sha256": digest,
                "original_support_rgba": self.old_rgba.tolist(),
                "used_support_rgba": self.new_rgba.tolist(), "physics_changed_for_render": False,
                "camera_mount_changed_for_render": False,
            }

    original_model_sha = original.file_sha256(root/MODEL)
    if original_model_sha != observed["model_xml_sha256"]:
        raise ValueError("Render model differs from source physical model")
    base.render_all(root, root/MODEL, trial, mj, cv2, capture_factory=MatteCapture)
    index_dir = root / DATA / "annotations" / trial
    original.write_json(index_dir / "appearance_manifest.json", {
        "config": str(CONFIG), "config_sha256": digest, "source_model_sha256": original_model_sha,
        "renderer_source_sha256": original.file_sha256(Path(base.__file__).resolve()),
        "appearance_implementation_sha256": original.file_sha256(Path(__file__).resolve()),
        "frame_index": str((index_dir/"frames.jsonl").relative_to(root)),
        "frame_index_sha256": original.file_sha256(index_dir/"frames.jsonl"),
        "source_summary": str(case.relative_to(root)), "source_summary_sha256": original.file_sha256(case),
        "physical_camera_extrinsics_changed": False,
    })


if __name__ == "__main__":
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--root", type=Path, required=True)
    p.add_argument("--trial", choices=TRIALS)
    p.add_argument("--freeze", action="store_true")
    a = p.parse_args()
    r = a.root.resolve(strict=True)
    check_root(r)
    if a.freeze == (a.trial is not None):
        p.error("choose --freeze or one --trial")
    if a.freeze:
        claim(r)
    else:
        render(r, a.trial)
