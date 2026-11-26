"""Index frozen VT-01 observations and keep geometry/contact evidence offline."""
import argparse
from bisect import bisect_right
from collections import Counter
import csv
import math
from pathlib import Path

from PIL import Image, ImageDraw

from study_vt import Frozen, SRC, csv_rows, dump, jsonl, read, read_rows, require, sha


def by_frame(path):
    rows = list(read_rows(path))
    result = {int(row["frame_id"]): row for row in rows}
    require(len(result) == len(rows), "Duplicate source frame: " + str(path))
    return result


def csv_read(path):
    with path.open(encoding="utf-8", newline="") as handle:
        return list(csv.DictReader(handle))


def xyzbox(box):
    if box and None not in box:
        x, y, w, h = box
        return [x, y, x + w, y + h]
    return None


def detection(status, box, confidence, mask, depth, **extra):
    return {"scheduled": status != "not_scheduled", "valid": status == "detected" and mask is not None,
            "status": status, "box_xyxy": xyzbox(box), "confidence": confidence, "mask_path": mask,
            "depth_support_ratio": depth, **extra}


def observation(key, pose, camera, model, object_id, rgb, depth, pred, *,
                depth_kind, tactile=None, delivery=None, decision=None, extra=None):
    return {**key, "camera_id": camera, "model_sha256": model, "object_id": object_id,
            "rgb_path": rgb, "depth_path": depth, "depth_kind": depth_kind,
            "rgbd_present": bool(rgb and depth), "pose": pose, "delivery_time_s": delivery,
            "decision_time_s": decision, "detection": pred, "tactile": tactile,
            "legality": {"native_yolo_delivery_verified": False,
                         "nominal_replay_rgbd_causally_available": (
                             delivery <= decision if delivery is not None and decision is not None else None),
                         "nominal_replay_tactile_causally_available": (
                             tactile["source_step"] <= tactile["delivery_step"] <= key["physics_step"]
                             if tactile and tactile.get("source_step") is not None else None)},
            **(extra or {})}


class History:
    def __init__(self):
        self.frozen = Frozen()
        self.observed = []
        self.supervision = []
        self.external_manifests = {}
        self.key_provenance = {}
        self.release_digests = []
        self.first_contact_tactile = None

    def ref(self, root, path, expected=None):
        if path is None:
            return None
        path = (root / path).resolve(strict=True)
        known = self.frozen.confirm(path)
        require(expected is None or known["sha256"] == expected, f"Input digest mismatch: {path}")
        return str(path)

    def source(self, label, path):
        return Path(self.ref(SRC[label], path))

    def external(self, path):
        manifest = path.parent / "manifest.json"
        if manifest not in self.external_manifests:
            self.external_manifests[manifest] = read(manifest)["files"]
            self.frozen.confirm(manifest)
        return self.ref(Path("/"), path, self.external_manifests[manifest][path.name]["sha256"])

    def add(self, obs, label):
        self.observed.append(obs)
        self.supervision.append(label)

    def e02b(self):
        root = SRC["E02B"]
        ds = "datasets/SIM_E02_B"
        rs = "results/SIM_E02_B"
        model = self.frozen.confirm(self.source("E02B", "models/SIM_E02_B/carton_proxy/model.xml"))["sha256"]
        split = read(self.source("E02B", f"{rs}/split_and_shortcut_audit.json"))
        groups = {name: g for g, row in split["groups"].items() for name in row["trial_ids"]
                  if g != "legacy_frozen_nominal_duplicated"}
        for trial in sorted([*groups, "p_view_a"]):
            formal = trial in groups
            source_id = f"E02B:{trial}"
            frames = self.source("E02B", f"{rs}/vision/{trial}_frames.jsonl")
            prefix = rs if formal else f"{rs}/physics_pilot_render"
            geom_file = self.source("E02B", f"{prefix}/visibility/{trial}.jsonl")
            depth_file = self.source("E02B", f"{prefix}/depth_quality/{trial}.jsonl")
            geo = by_frame(geom_file)
            depth = by_frame(depth_file)
            self.key_provenance[source_id] = [str(p) for p in (frames, geom_file, depth_file)]
            delivery = {}
            predictions = {}
            dense_truth = {}
            if formal:
                delivery_path = self.source("E02B", f"{ds}/sensor_observation/nominal/{trial}/camera_aligned.jsonl")
                pred_file = self.source("E02B", f"{ds}/yolo_predictions/{trial}/predictions.jsonl")
                truth_file = self.source("E02B", f"{ds}/physics_truth/{trial}/steps.jsonl")
                delivery = by_frame(delivery_path)
                predictions = by_frame(pred_file)
                dense_truth = {row["step"]: row for row in read_rows(truth_file)}
                self.key_provenance[source_id].extend(str(p) for p in (delivery_path, pred_file, truth_file))
                if trial == "view_contact_01":
                    t_path = self.source("E02B", f"{ds}/sensor_observation/nominal/{trial}/tactile_samples.jsonl")
                    self.key_provenance[source_id].append(str(t_path))
                    rows = (x["tactile_observation"] for x in read_rows(t_path))
                    self.first_contact_tactile = next(x for x in rows if x["quality"]["sensor_valid"]
                                                      and all(x["valid_mask"])
                                                      and max(x["virtual_tactile_left"], x["virtual_tactile_right"]) > 0)
            for row in read_rows(frames):
                fid = row["frame_id"]
                t = row["time_s"]
                step = row["step"]
                r, q = geo[fid], depth[fid]
                require(r["timestamp_sim"] == q["timestamp_sim"] == t, f"Frame/clock join failed: {trial}/{fid}")
                d, p, truth = delivery.get(fid, {}), predictions.get(fid, {}), dense_truth.get(step, {})
                tactile = d.get("sensor_observation", {}).get("tactile_observation")
                if d:
                    require(d["physics_step"] == step and d["timestamp_sim"] == t, "Mismatched frame delivery")
                    require(d["visual_source_step"] == step and d["visual_delivery_step"] <= step,
                            f"Source may not be used at frame step: {trial}/{fid}")
                key = {"source_id": source_id, "source_group_id": groups.get(trial, "E02B_pilot_excluded"),
                       "frame_id": fid, "time_domain": "mujoco_simulation", "source_time_s": t, "physics_step": step}
                pred = detection(row["detection_status"], row["predicted_bbox_xywh"], row["confidence"],
                                 self.ref(root, row["prediction_mask_path"], p.get("predicted_mask_sha256")),
                                 row["prediction_depth_valid_ratio"], mask_area_px=p.get("mask_area"),
                                 centroid_uv_px=p.get("mask_centroid_uv_px"), offline_elapsed_wall_s=p.get("prediction_time_wall_s"))
                payload = observation(key, r["camera_pose"], r["camera_id"], model, "CARTON_REAL_001 research proxy",
                                      self.ref(root, row["rgb_path"]), self.ref(root, row["depth_path"]), pred,
                                      depth_kind="ideal axial depth, metres",
                                      tactile=tactile,
                                      delivery=t - (step - d["visual_delivery_step"]) * .002 if d else None,
                                      decision=t if d else None,
                                      extra={"camera_intrinsics": r["camera_intrinsics"],
                                             "delivery_scope": "archived nominal replay, detector completion not timestamped" if d else None,
                                             "regular_sample": row["regular_sample"], "tracking_state": row["tracking_status"],
                                             "tracking_age_s": row["track_age_s"], "track_recovery": row["track_recovered_after_miss"],
                                             "appearance": r.get("appearance_condition", "original grey support pilot"),
                                             "depth_support_path": self.ref(root, q["depth_support_mask"])})
                ev = {**key, "phase": r["phase"], "evaluation_kind": "simulation-derived ground truth",
                      "geometry": self.geometry(root, r, q),
                      "contact": {"state": row["contact_state_gt_offline_only"],
                                  "left_force_n": row["left_force_gt_offline_only_N"],
                                  "right_force_n": row["right_force_gt_offline_only_N"]},
                      "target_pose": truth.get("object_pose_gt"),
                      "native_failure_or_status": row["native_failure_or_status"],
                      "prediction_visible_iou": row["prediction_visible_iou"],
                      "target_prediction_agrees": row["target_prediction_agrees"]}
                self.add(payload, ev)

    def r27(self, camera_rows):
        native_cache = {}
        check = list(read_rows(camera_rows))
        require(len(check) == 246, "Expected six sealed 41-frame r27 display sequences")
        audit_path = "datasets/supervision/r27_wrist_camera_geometry.jsonl"
        self.release_digests.append({"path": audit_path, "path_scope": "release_relative",
                                     "sha256": sha(camera_rows), "archive_digest_compared": False})
        for row in check:
            original_key = row["source_id"]
            target = original_key.split("__")[1]
            grip = original_key.startswith("GRIP__")
            label = "GRIP" if grip else "REUSE"
            source_id = original_key if grip else "REUSE__fixed_close"
            if source_id not in native_cache:
                base = f"runs/{target}/physics" if grip else "native_runs/fixed_close/physics"
                scene = self.source(label, f"{base}/scene/model.xml")
                require(self.frozen.confirm(scene)["sha256"] == row["model_sha256"], f"r27 model mismatch {source_id}")
                trace = self.source(label, f"{base}/round_00/trajectory.jsonl")
                tactile = self.source(label, f"{base}/research/abstract_delivery.jsonl" if grip else
                                      "research/native_sensor/abstract_tactile_observations.jsonl")
                frame_index = self.source(label, f"{base}/rgbd/frames.jsonl")
                dense = {r["real_mj_step_calls"]: r for r in read_rows(trace)}
                released = list(read_rows(tactile))
                times = [r["delivery_step"] for r in released]
                require(times == sorted(times), "r27 tactile release order")
                native_cache[source_id] = dense, times, released
                self.key_provenance[source_id] = [*map(str, (scene, trace, tactile, frame_index)), audit_path]
            dense, times, released = native_cache[source_id]
            k = row["physics_step"]
            t = row["source_time_s"]
            require(abs(t - k * .002) <= 1e-9, "r27 exposure timing")
            i = bisect_right(times, k) - 1
            touch = None
            if i >= 0:
                r = released[i]
                require(r["source_step"] <= r["delivery_step"] <= k, "r27 noncausal tactile")
                touch = {"source_step": r["source_step"], "delivery_step": r["delivery_step"],
                         "virtual_tactile_left": r.get("left", r.get("virtual_tactile_left")),
                         "virtual_tactile_right": r.get("right", r.get("virtual_tactile_right")),
                         "valid_mask": [r["valid_left"], r["valid_right"]],
                         "source_timestamp_sim": r["source_time_s"], "delivery_timestamp_sim": r["delivery_time_s"],
                         "quality": {"sample_age": round(t-r["source_time_s"], 9), "calibration_valid": False,
                                     "mapping_valid": True, "physical_channel_mapping_valid": False},
                         "source_type": "abstract_simulation", "delivery_basis": (
                             "original in-process observer" if grip else "original offline diagnostic replay")}
            key = {"source_id": source_id, "source_group_id": row["source_group_id"],
                   "frame_id": row["frame_id"], "time_domain": "mujoco_simulation", "source_time_s": t, "physics_step": k}
            rgb = self.ref(SRC[label], row["raw_rgb"]["path"], row["raw_rgb"]["sha256"])
            depth = self.ref(SRC[label], row["raw_depth"]["path"], row["raw_depth"]["sha256"])
            pose = {"position_m": row["camera_world_xyz_m"],
                    "rotation_to_base_optical": row["camera_world_from_optical_rotation"]}
            payload = observation(key, pose, row["sensor_camera"], row["model_sha256"], "r27 diagnostic 80×40×30 mm box",
                                  rgb, depth, detection("not_scheduled", None, None, None, None),
                                  depth_kind="ideal axial depth in metres", tactile=touch,
                                  extra={"regular_sample": True, "native_run_id": row["run_id"],
                                         "full_depth_positive_finite_fraction": row["raw_depth_valid_fraction"],
                                         "delivery_scope": "archived display only, no estimator handoff"})
            contact = None
            if k in dense:
                m = dense[k]["measurement"]
                force = {"Link7": 0., "Link8": 0.}
                for c in m["contact_pairs"]:
                    for name in force:
                        if ({c["body1"], c["body2"]} == {"diagnostic_target", name}
                                and c["distance_m"] <= 0 and c["normal_force_n"] > 1e-6):
                            force[name] += c["normal_force_n"]
                left, right = (force[x] > 0 for x in ("Link7", "Link8"))
                contact = {"state": "bilateral" if left and right else "left_only" if left else "right_only" if right else "none",
                           "left": left, "right": right, "left_force_n": force["Link7"], "right_force_n": force["Link8"]}
            ev = {**key, "phase": row["source_phase"], "evaluation_kind": "simulation-derived ground truth",
                  "geometry": {"state": row["geometry_state"], "visible_pixels": row["target_visible_pixels"],
                               "projected_in_frame_pixels": row["target_projected_in_frustum_pixels"],
                               "fov_truncated": None, "in_fov": row["target_in_frustum"],
                               "visibility_ratio_in_frame": row["within_frame_visible_share"],
                               "target_depth_supported_valid_ratio": row["target_raw_depth_valid_fraction"],
                               "first_surface_geom_histogram": row["first_surface_geom_histogram"]},
                  "contact": contact, "target_pose": {"position_world_m": row["target_world_xyz_m_supervision"]}}
            self.add(payload, ev)

    def geometry(self, root, frame, depth):
        return {"state": frame["visibility_state"], "visible_pixels": frame["visible_area_px"],
                "projected_in_frame_pixels": frame["projected_area_px"],
                "full_projection_pixels": frame["full_projection_area_px"], "fov_coverage": frame["fov_coverage"],
                "fov_truncated": frame["fov_truncated"], "frustum_depth_clipped": frame["frustum_depth_clipped"],
                "visibility_ratio_in_frame": frame["visibility_ratio"], "occlusion_ratio_in_frame": frame["occlusion_ratio"],
                "occlusion_sources": frame["occlusion_sources"],
                "visible_mask_path": self.ref(root, frame["gt_visible_mask"]),
                "projected_mask_path": self.ref(root, frame["gt_projected_mask"]),
                "target_depth_supported_valid_ratio": depth["supported_domain_valid_depth_ratio"],
                "target_depth_support_fraction": depth["support_fraction"],
                "target_depth_valid_pixels": depth["valid_depth_pixels"]}

    def e01(self):
        root = SRC["E01"]
        ds = "datasets/SIM_E01"
        rs = "results/SIM_E01"
        model = self.frozen.confirm(self.source("E01", "models/SIM_E01/carton_nominal/model.xml"))["sha256"]
        repeat = read(self.source("E01", f"{rs}/contact/nominal_physics_repeat_audit.json"))
        require(repeat["passed"] and repeat["phase_event_equal"], "Repeat evidence changed")
        for trial in ("nominal_01", "nominal_02"):
            source_id = f"E01:{trial}"
            f_path = self.source("E01", f"{ds}/annotations/{trial}/multimodal_frames.jsonl")
            v_path = self.source("E01", f"{rs}/visibility/{trial}.jsonl")
            q_path = self.source("E01", f"{rs}/depth_quality/{trial}.jsonl")
            d_path = self.source("E01", f"{ds}/yolo_predictions/{trial}/predictions.jsonl")
            self.key_provenance[source_id] = list(map(str, (f_path, v_path, q_path, d_path)))
            geo, depth, predictions = map(by_frame, (v_path, q_path, d_path))
            for row in read_rows(f_path):
                fid = row["frame_id"]
                t = row["timestamp_sim"]
                vis = row["visual_observation"]
                r, q, p = geo[fid], depth[fid], predictions[fid]
                require(r["timestamp_sim"] == q["timestamp_sim"] == p["timestamp_sim"] == t,
                        f"Frame/clock join failed: {trial}/{fid}")
                key = {"source_id": source_id, "source_group_id": "legacy_frozen_nominal_duplicated",
                       "frame_id": fid, "time_domain": "mujoco_simulation", "source_time_s": t,
                       "physics_step": row["physics_step"]}
                pred = detection(p["detection_status"], p["predicted_bbox"], p["confidence"],
                                 self.ref(root, p["predicted_mask"]), (p.get("depth_quality") or {}).get("valid_depth_ratio"),
                                 mask_area_px=p.get("mask_area"), offline_elapsed_wall_s=p.get("prediction_time_wall_s"))
                payload = observation(key, r["camera_pose"], r["camera_id"], model, "CARTON_REAL_001 research proxy",
                                      self.ref(root, vis["rgb_path"]), self.ref(root, vis["depth_path"]), pred,
                                      depth_kind="ideal axial depth, metres",
                                      extra={"camera_intrinsics": r["camera_intrinsics"],
                                             "archived_render_wall_timestamp": row["timestamp_wall"],
                                             "regular_sample": row["regular_sample"], "tracking_state": vis["tracking_status"],
                                             "tracking_age_s": vis["observation_age"],
                                             "depth_support_path": self.ref(root, q["depth_support_mask"])})
                truth = row["simulation_contact_truth"]
                ev = {**key, "phase": row["simulation_phase"], "evaluation_kind": "simulation-derived ground truth",
                      "geometry": self.geometry(root, r, q),
                      "contact": {"state": truth["contact_state_gt"], "left": truth["left_contact_gt"],
                                  "right": truth["right_contact_gt"], "left_force_n": truth["left_contact_force_gt"],
                                  "right_force_n": truth["right_contact_force_gt"]},
                      "target_pose": row["simulation_visual_truth"]["object_pose_gt"]}
                require(not row["tactile_observation_placeholder"]["available"], "E01 tactile placeholder changed")
                self.add(payload, ev)

    def carton(self):
        root = SRC["CARTON01"]
        real = self.source("CARTON01", "datasets/carton_predictions/real/predictions.json")
        sim = self.source("CARTON01", "datasets/carton_predictions/simulation_v3_verified/predictions.json")
        tracking_file = self.source("CARTON02", "results/tracking/frame_metrics.csv")
        geometry_file = self.source("CARTON02", "results/cross_view/geometry_frames.json")
        ann_index = self.source("CARTON03", "annotation_task/annotation_status.csv")
        status = {r["image_id"]: r for r in csv_read(ann_index)}
        tracking = {(r["burst"], r["frame_id"]): r for r in csv_read(tracking_file)}
        geometry = {(r["view"], r["frame_id"]): r for r in read(geometry_file) if r["depth_domain"] == "rectified"}
        first_stamp = {}
        for row in read(real):
            burst, fid = row["burst"], row["frame_id"]
            view = burst.split("_")[0]
            source_id = f"CARTON-REAL:{view}"
            self.key_provenance[source_id] = list(map(str, (real, tracking_file, geometry_file, ann_index)))
            track = tracking[burst, fid]
            rgb = self.ref(root, row["rgb_path"], row["input_sha256"])
            depth = self.ref(root, row["depth_path"], track["depth_input_sha256"])
            m = read(Path(self.ref(root, track["metadata_input_path"], track["metadata_input_sha256"])))
            up = read(Path(self.ref(root, row["metadata_path"])))
            stamp = m["rgb"]["stamp_ns"]
            require(stamp == int(track["stamp_ns"]), f"Real clock mismatch: {burst}/{fid}")
            t = (stamp - first_stamp.setdefault(burst, stamp)) / 1e9
            native_root = Path(row["origin"]["rgb.png"]["source_path"]).parent
            native_depth = self.external(native_root / "depth_native.npy")
            native_rgb = self.external(native_root / "color_native.npy")
            key = {"source_id": source_id, "source_group_id": "real_scene_20261024T013402Z_c524f8be",
                   "frame_id": int(fid), "time_domain": "ROS_host_read_relative_to_burst",
                   "source_time_s": t, "physics_step": None}
            shutter = {n: up["device_frames"].get(n) for n in ("color", "depth")}
            pred = detection(row["status"], row["bbox_xywh"], row["confidence"],
                             self.ref(root, row["predicted_mask_path"], track["observed_mask_sha256"] or None),
                             row["mask_depth_valid_fraction"], mask_area_px=row["mask_pixels"],
                             centroid_uv_px=row["centroid_xy"], offline_elapsed_wall_s=row["inference_wall_s"])
            payload = observation(key, m["T_base_from_color_optical"]["rgb"], "D405 historical wrist",
                                  None, "CARTON_REAL_001 physical packaging", rgb, depth, pred,
                                  depth_kind="D405 aligned then rectified, unfiltered Z16 with scale",
                                  extra={"absolute_source_rgb_stamp_ns": stamp,
                                         "host_rgb_receipt_relative_s": (m["rgb"]["received_ros_ns"]-first_stamp[burst])/1e9,
                                         "host_processed_depth_receipt_relative_s": (m["depth_processed"]["received_ros_ns"]-first_stamp[burst])/1e9,
                                         "host_rgb_receipt_ns": m["rgb"]["received_ros_ns"],
                                         "host_processed_depth_receipt_ns": m["depth_processed"]["received_ros_ns"],
                                         "depth_receipt_scope": "timestamp refers to processed sibling; exact unfiltered delivery unknown",
                                         "source_timestamp_meaning": up["timestamp_meaning"], "device_frame_timing": shutter,
                                         "registration_independently_verified": m["registration_verified"],
                                         "depth_scale_m_per_unit": row["depth_scale_m"],
                                         "native_rgb_path": native_rgb, "native_depth_path": native_depth,
                                         "tracking_state": track["state"], "tracking_age_s": float(track["observation_age_s"]) if track["observation_age_s"] else None,
                                         "tracking_fresh_observation": track["fresh_observation"] == "True"})
            name = f"{view}_{fid}"
            annotation = self.source("CARTON03", f"annotations/round_01/{name}.json")
            lab = read(annotation)
            ann_img = self.source("CARTON03", f"annotation_task/images/{name}.png")
            require(ann_img == (annotation.parent / lab["imagePath"]).resolve(), str(annotation))
            require(self.frozen.confirm(ann_img)["sha256"] == row["input_sha256"], str(annotation))
            width, height = lab["imageWidth"], lab["imageHeight"]
            require((width, height) == (m["rgb"]["width"], m["rgb"]["height"]), str(annotation))
            mask = Image.new("1", (width, height))
            draw = ImageDraw.Draw(mask)
            for shape in lab["shapes"]:
                points = shape["points"]
                valid = (shape["shape_type"] == "polygon" and shape["label"] == "carton_visible" and len(points) >= 3 and
                         all(math.isfinite(x) and 0 <= x < width and math.isfinite(y) and 0 <= y < height for x, y in points))
                require(valid, f"Invalid visible polygon: {name}")
                draw.polygon([tuple(p) for p in points], fill=1)
            total_visible = sum(mask.getdata())
            require(total_visible > 0 and not any(lab["flags"].values()), f"Annotation evidence absent: {name}")
            r = geometry[view, fid]
            ev = {**key, "phase": "static", "evaluation_kind": "human polygon and geometric reference, real image",
                  "geometry": {"state": "human_visible", "visible_pixels": total_visible,
                               "projected_in_frame_pixels": None, "fov_coverage": None, "visibility_ratio_in_frame": None,
                               "polygon_source": str(annotation), "shape_count": len(lab["shapes"]),
                               "formal_status_completed": status[name]["annotation_completed"] == "true",
                               "manual_plane_depth_supported_valid_ratio": r["fit_roi_supported_valid_fraction"],
                               "manual_corners_px": r["corners_px"], "fit_plane_rms_mm": r["rms_mm"]},
                  "contact": None}
            self.add(payload, ev)
        for row in read(sim):
            condition = row["sample_id"]
            source_id = f"CARTON01-STATIC:{condition}"
            p = self.ref(root, row["diagnostics_path"])
            d = read(Path(p))
            model = self.frozen.confirm(self.source("CARTON01", row["model_path"]))["sha256"]
            self.key_provenance[source_id] = [str(sim), p]
            pred = detection(row["status"], row["bbox_xywh"], row["confidence"],
                             self.ref(root, row["predicted_mask_path"]), row["mask_depth_valid_fraction"],
                             mask_area_px=row["mask_pixels"], centroid_uv_px=row["centroid_xy"],
                             offline_elapsed_wall_s=row["inference_wall_s"])
            key = {"source_id": source_id, "source_group_id": "static_proxy_C01_same_source_appearance",
                   "frame_id": 0, "time_domain": "static_render_without_step", "source_time_s": None,
                   "physics_step": None}
            obs = observation(key, d["T_base_from_optical_mujoco"], d["camera"], model,
                              "CARTON_REAL_001 visual surface proxy",
                              self.ref(root, row["rgb_path"], row["rgb_sha256"]),
                              self.ref(root, row["depth_path"], row["depth_sha256"]), pred,
                              depth_kind="ideal axial depth in metres; static appearance perturbation")
            ev = {**key, "phase": "static", "evaluation_kind": "simulation-derived ground truth",
                  "geometry": {"state": "proxy_visible" if row["target_pixels"] else "no_pixels",
                               "visible_pixels": row["target_pixels"],
                               "visible_mask_path": self.ref(root, row["target_mask_path"], row["target_mask_sha256"])},
                  "contact": None}
            self.add(obs, ev)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--r27-camera", type=Path, required=True,
                        help="offline geometry JSONL from audit_vt01_r27_camera.py")
    args = parser.parse_args()
    h = History()
    h.e02b()
    h.e01()
    h.carton()
    h.r27(args.r27_camera)
    root = args.output
    jsonl(root / "datasets/historical/frame_observation.jsonl", h.observed)
    jsonl(root / "datasets/supervision/historical_frame_evaluation.jsonl", h.supervision)
    dump(root / "audit/historical_source_inventory.json", {
        "files": sorted([*h.frozen.available.values(), *h.release_digests], key=lambda row: row["path"]),
        "tables_per_source": h.key_provenance,
        "scope": "SHA-256 archived comparison if present; raw originals additionally compared with per-frame manifests."
    })
    summarize(root, h.observed, h.supervision, h.first_contact_tactile)


def summarize(root, obs, evs, first_tactile):
    by_source = {}
    detail = {}
    for o, e in zip(obs, evs):
        source = o["source_id"]
        by_source.setdefault(source, []).append(o)
        detail.setdefault(source, []).append(e)
    rows = []
    for source, values in by_source.items():
        labels = detail[source]
        t = [v["source_time_s"] for v in values]
        d = [v["detection"] for v in values]
        g = [v["geometry"] for v in labels]
        physical = [v["contact"]["state"] if v["contact"] else None for v in labels]
        rows.append({
            "source_id": source, "source_group_id": values[0]["source_group_id"],
            "time_domain": values[0]["time_domain"], "captured_frames": len(values),
            "rgbd_pairs": sum(v["rgbd_present"] for v in values),
            "detector_scheduled": sum(v["scheduled"] for v in d),
            "detector_valid": sum(v["valid"] for v in d),
            "valid_verified_by_gt": sum(v.get("target_prediction_agrees", False) is True and p["valid"] for v, p in zip(labels,d)),
            "visible_sensor_pairs_with_miss": sum(
                o["rgbd_present"] and v["visible_pixels"] > 0 and p["status"] == "no_detection"
                for o, v, p in zip(values, g, d)
            ),
            "target_visible_frames": sum(v["visible_pixels"] > 0 for v in g),
            "fov_truncated_frames": sum(v.get("fov_truncated") is True for v in g),
            "entirely_outside_fov_frames": sum(v.get("in_fov") is False or v["state"] == "outside_frustum" for v in g),
            "partial_entity_occlusion_frames": sum(v["state"] == "partial_occlusion" for v in g),
            "complete_entity_occlusion_frames": sum(v["state"] in ("complete_occlusion", "fully_occluded") for v in g),
            "target_depth_locally_incomplete_frames": sum(
                v.get("target_depth_supported_valid_ratio") is not None and v["target_depth_supported_valid_ratio"] < 1
                for v in g
            ),
            "contact_frames": sum(c is not None and c != "none" for c in physical),
            "detector_contact_overlap_frames": sum(c is not None and c != "none" and p["valid"] for c, p in zip(physical, d)),
            "detected_target_frames_with_tactile_gt_zero": sum(c == "none" and p["valid"] for c, p in zip(physical, d)),
            "actual_source_span_s": round(t[-1] - t[0], 9) if t[0] is not None else None,
            "actual_delivery_verified_for_detector": False,
        })
    csv_rows(root / "results/historical_source_coverage.csv", rows)
    seq = by_source["E02B:view_contact_01"]
    labels = detail["E02B:view_contact_01"]
    positives = [o for o in seq if o["detection"]["valid"]]
    contact = next((o, l) for o, l in zip(seq, labels) if l["contact"]["state"] != "none")
    missed = next((o, l) for o, l in zip(seq, labels)
                  if o["source_time_s"] > positives[-1]["source_time_s"] and o["detection"]["status"] == "no_detection")
    delta = round(contact[0]["source_time_s"] - positives[-1]["source_time_s"], 9)
    dump(root / "audit/historical_summary.json", {
        "rows": rows, "total_frame_records": len(obs), "source_sequence_count": len(rows),
        "role": "diagnostic archive audit, physics branches and context sources are not interchangeable",
        "status_for_formal_fusion": "DATASET_PARTIAL",
        "view_contact": {
            "last_positive_frame_id": positives[-1]["frame_id"], "last_positive_sample_s": positives[-1]["source_time_s"],
            "first_subsequent_miss_frame_id": missed[0]["frame_id"], "first_subsequent_miss_sample_s": missed[0]["source_time_s"],
            "first_subsequent_miss_geometry": missed[1]["geometry"],
            "first_contact_frame_id": contact[0]["frame_id"], "first_contact_sample_s": contact[0]["source_time_s"],
            "first_contact_detector_status": contact[0]["detection"]["status"],
            "first_contact_geometry": contact[1]["geometry"], "time_since_last_detection_at_contact_s": delta,
            "first_nonzero_tactile_source_s": first_tactile["source_timestamp_sim"],
            "first_nonzero_tactile_delivery_s": first_tactile["delivery_timestamp_sim"],
            "first_nonzero_tactile_right": first_tactile["virtual_tactile_right"],
            "time_since_last_detection_at_first_nonzero_delivery_s": round(
                first_tactile["delivery_timestamp_sim"] - positives[-1]["source_time_s"], 9)
        },
        "class_counts_from_physical_frame_truth": dict(Counter(e["contact"]["state"] for e in evs if e["contact"])),
        "formal_Carton03_evaluation_completed": False, "manual_annotation_json_seen": 30,
        "archived_Carton03_admin_flags_complete": sum(e["geometry"].get("formal_status_completed", False) for e in evs)
    })


if __name__ == "__main__":
    main()
