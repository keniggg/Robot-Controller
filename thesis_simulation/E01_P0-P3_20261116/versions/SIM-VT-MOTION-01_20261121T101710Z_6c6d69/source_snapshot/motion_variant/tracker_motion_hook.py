"""Causal archived RGB-D mask trackers without any supervision access."""

from dataclasses import dataclass
import math

import cv2
import numpy as np


@dataclass(frozen=True)
class Frame:
    frame_id: int
    source_step: int
    source_s: float
    delivery_step: int
    delivery_s: float
    gray: object
    depth: object
    support: object
    valid_depth: object
    intrinsics: object
    pose: object


@dataclass(frozen=True)
class State:
    frame: Frame
    mask: np.ndarray


class Reject(Exception):
    """An online-visible cause for withholding the observation."""

    def __init__(self, reason, proposal=None, proposal_stage=None):
        super().__init__(reason)
        self.proposal = proposal
        self.proposal_stage = proposal_stage


def _intrinsics(meta, shape):
    intrinsic = meta.get("camera_intrinsics")
    if not isinstance(intrinsic, dict):
        return None
    if intrinsic.get("depth_unit") != "m" or (intrinsic.get("height"), intrinsic.get("width")) != shape:
        return None
    try:
        out = np.asarray([intrinsic[k] for k in ("fx", "fy", "cx", "cy")], dtype=float)
    except (KeyError, TypeError, ValueError):
        return None
    return out if np.isfinite(out).all() and min(out[:2]) > 0 else None


def _pose(meta, tolerance):
    msg = meta.get("camera_pose")
    if not isinstance(msg, dict) or msg.get("optical_axes") != "x right y down z forward":
        return None
    try:
        r = np.asarray(msg["R_world_from_optical"], dtype=float)
        p = np.asarray(msg["position_m"], dtype=float)
    except (KeyError, TypeError, ValueError):
        return None
    if r.shape != (3, 3) or p.shape != (3,) or not np.isfinite(r).all() or not np.isfinite(p).all():
        return None
    if np.max(np.abs(r.T @ r - np.eye(3))) > tolerance or abs(np.linalg.det(r) - 1.) > tolerance:
        return None
    return r, p


def depth_metrics(frame, mask):
    if frame.valid_depth is None:
        return None
    support = frame.support & mask
    n_mask = int(mask.sum())
    n_support = int(support.sum())
    n_valid = int((frame.valid_depth & mask).sum())
    return {
        "predicted_mask_pixels": n_mask,
        "predicted_support_pixels": n_support,
        "predicted_valid_depth_pixels": n_valid,
        "predicted_depth_valid_fraction": n_valid / n_support if n_support else None,
        "predicted_depth_coverage_of_mask": n_valid / n_mask if n_mask else None,
    }


def _region(mask):
    if mask is None:
        return None, None
    v, u = np.nonzero(mask)
    if not len(u):
        return None, None
    x0, y0 = int(u.min()), int(v.min())
    return [x0, y0, int(u.max()) + 1 - x0, int(v.max()) + 1 - y0], [float(u.mean()), float(v.mean())]


def _age(delivery_s, source_s):
    return round(delivery_s - source_s, 12)


def _image_points(shape, uv):
    height, width = shape
    good = np.isfinite(uv).all(axis=1)
    good &= (uv[:, 0] >= 0) & (uv[:, 0] <= width - 1) & (uv[:, 1] >= 0) & (uv[:, 1] <= height - 1)
    u = np.clip(np.rint(np.where(good, uv[:, 0], 0)), 0, width - 1).astype(int)
    v = np.clip(np.rint(np.where(good, uv[:, 1], 0)), 0, height - 1).astype(int)
    return good, u, v


def backproject(uv, z, intrinsics):
    """SIM-E01 frozen aligned axial-depth inverse projection, optical metres."""
    fx, fy, cx, cy = intrinsics
    return np.column_stack(((uv[:, 0] - cx) * z / fx, (uv[:, 1] - cy) * z / fy, z))


def _project_unchanged(previous, current, uv, z):
    old_r, old_p = previous.pose
    new_r, new_p = current.pose
    points_old = backproject(uv, z, previous.intrinsics)
    points_new = (points_old @ old_r.T + old_p - new_p) @ new_r
    fx, fy, cx, cy = current.intrinsics
    z_new = points_new[:, 2]
    valid = np.isfinite(points_new).all(axis=1) & (z_new > 0)
    safe_z = np.where(valid, z_new, 1.)
    pixels = np.column_stack((points_new[:, 0] / safe_z * fx + cx, points_new[:, 1] / safe_z * fy + cy))
    return pixels, z_new, valid


class TrackerSuite:
    """Sequential per-trial tracker. Only independent accepted YOLO can reseed it."""

    def __init__(self, config):
        self.cfg = config
        self.state = {"V1": None, "V2": None}
        self.last_failure = {"V1": None, "V2": None}
        self.rejected_proposals = {"V1": None, "V2": None}
        self.last_detector = None
        self.last_evidence = {"V0": None, "V1": None, "V2": None}
        self.previous_source_step = -1
        self.previous_delivery_step = -1
        self.previous_source_s = -math.inf
        self.previous_delivery_s = -math.inf
        cv2.setNumThreads(1)
        cv2.setRNGSeed(config["ransac_seed"])

    def _frame(self, meta, rgb, depth, support):
        source = meta["source_time_s"]
        delivery = meta["delivery_time_s"]
        source_step = meta["source_step"]
        delivery_step = meta["delivery_step"]
        if not all(isinstance(v, int) for v in (source_step, delivery_step)) or not (
            self.previous_source_step < source_step <= delivery_step
            and self.previous_delivery_step <= delivery_step
            and meta.get("regular_sample", True)
        ):
            raise ValueError("Expected strictly novel, regular, causally delivered exposure")
        if not all(math.isfinite(v) for v in (source, delivery)) or not (
            source > self.previous_source_s and delivery >= self.previous_delivery_s
            and source <= delivery + 1e-9
        ):
            raise ValueError("Observation belongs to a future, reversed or nonfinite clock")
        self.previous_source_step = source_step
        self.previous_delivery_step = delivery_step
        self.previous_source_s = source
        self.previous_delivery_s = delivery
        good_rgb = isinstance(rgb, np.ndarray) and rgb.ndim == 3 and rgb.shape[2] == 3 and rgb.dtype == np.uint8
        shape = rgb.shape[:2] if good_rgb else (depth.shape if isinstance(depth, np.ndarray) and depth.ndim == 2 else None)
        gray = cv2.cvtColor(rgb, cv2.COLOR_BGR2GRAY) if good_rgb else None
        good_depth = (isinstance(depth, np.ndarray) and depth.dtype.kind == "f"
                      and isinstance(support, np.ndarray) and support.dtype == np.bool_
                      and depth.shape == support.shape == shape)
        valid = None
        if good_depth:
            valid = support & np.isfinite(depth) & (depth >= self.cfg["depth_metric_min_m"]) & (
                depth <= self.cfg["depth_metric_max_m"]
            )
        return Frame(
            meta["frame_id"], source_step, source, delivery_step, delivery,
            gray, depth if good_depth else None, support if good_depth else None, valid,
            _intrinsics(meta, shape), _pose(meta, self.cfg["pose_orthogonality_tolerance"]),
        )

    def _observe_affine(self, affine):
        pass

    def _rasterize(self, previous, current, affine):
        height, width = current.gray.shape
        return cv2.warpAffine(previous.mask.astype(np.uint8), affine,
                              (width, height), flags=cv2.INTER_NEAREST).astype(bool)

    def _select_motion_pool(self, previous, current, old_xy, new_xy, fb_errors):
        return old_xy, new_xy

    def _capture_motion_fit(self, affine, inliers, residual, hit):
        pass

    def _flow(self, previous, current, diagnostics):
        c = self.cfg
        old, pmask = previous.frame, previous.mask
        if current.gray is None:
            raise Reject("current_rgb_unavailable")
        if old.gray is None or current.gray.shape != old.gray.shape:
            raise Reject("rgb_pair_raster_mismatch")
        corners = cv2.goodFeaturesToTrack(
            old.gray, maxCorners=c["feature_max_count"], qualityLevel=c["feature_quality_level"],
            minDistance=c["feature_min_distance_px"], blockSize=c["feature_block_size_px"],
            mask=pmask.astype(np.uint8),
        )
        diagnostics["features_detected"] = len(corners) if corners is not None else 0
        if corners is None or len(corners) < c["min_inliers"]:
            raise Reject("too_few_foreground_features")
        options = {
            "winSize": (c["flow_window_size_px"],) * 2,
            "maxLevel": c["flow_max_level"],
            "criteria": (cv2.TERM_CRITERIA_COUNT | cv2.TERM_CRITERIA_EPS, c["flow_iteration_count"], c["flow_epsilon_px"]),
            "minEigThreshold": c["flow_min_eigenvalue"],
        }
        following, fstatus, _ = cv2.calcOpticalFlowPyrLK(old.gray, current.gray, corners, None, **options)
        if following is None or fstatus is None:
            raise Reject("forward_flow_unavailable")
        keep = fstatus.reshape(-1).astype(bool) & _image_points(current.gray.shape, following.reshape(-1, 2))[0]
        diagnostics["features_forward"] = int(keep.sum())
        if not keep.any():
            raise Reject("all_features_lost_or_out_of_frame")
        old_uv, new_uv = corners[keep], following[keep]
        backward, bstatus, _ = cv2.calcOpticalFlowPyrLK(current.gray, old.gray, new_uv, None, **options)
        if backward is None or bstatus is None:
            raise Reject("backward_flow_unavailable")
        fb_err = np.linalg.norm(backward.reshape(-1, 2) - old_uv.reshape(-1, 2), axis=1)
        comparable = bstatus.reshape(-1).astype(bool) & np.isfinite(fb_err)
        diagnostics["forward_backward_error_median_px"] = float(np.median(fb_err[comparable])) if comparable.any() else None
        keep_fb = comparable & (fb_err <= c["forward_backward_error_max_px"])
        diagnostics["features_forward_backward"] = int(keep_fb.sum())
        old_xy, new_xy = old_uv[keep_fb].reshape(-1, 2), new_uv[keep_fb].reshape(-1, 2)
        old_xy, new_xy = self._select_motion_pool(previous, current, old_xy, new_xy, fb_err[keep_fb])
        if len(old_xy) < c["min_inliers"]:
            raise Reject("too_few_forward_backward_consistent_features")
        return self._fit_pool(previous, current, old_xy, new_xy, diagnostics)

    def _fit_pool(self, previous, current, old_xy, new_xy, diagnostics):
        c, pmask = self.cfg, previous.mask
        affine, inliers = cv2.estimateAffinePartial2D(
            old_xy, new_xy, method=cv2.RANSAC, ransacReprojThreshold=c["ransac_reprojection_max_px"],
            maxIters=c["ransac_iteration_count"], confidence=c["ransac_confidence"], refineIters=5,
        )
        if affine is None or inliers is None or not np.isfinite(affine).all():
            raise Reject("ransac_geometry_unavailable")
        self._observe_affine(affine)
        model_residual = np.linalg.norm(old_xy @ affine[:, :2].T + affine[:, 2] - new_xy, axis=1)
        hit = inliers.reshape(-1).astype(bool) & (model_residual <= c["ransac_reprojection_max_px"])
        self._capture_motion_fit(affine, inliers, model_residual, hit)
        n_hit = int(hit.sum())
        frac = float(n_hit / len(hit))
        diagnostics["features_inlier_count"] = n_hit
        diagnostics["features_inlier_fraction"] = frac
        diagnostics["ransac_error_median_px"] = float(np.median(model_residual[hit])) if n_hit else None
        if n_hit < c["min_inliers"] or frac < c["min_inlier_fraction"]:
            raise Reject("ransac_inlier_support_too_low")
        old_bbox, _ = _region(pmask)
        spread = np.ptp(old_xy[hit], axis=0) / np.maximum(1, old_bbox[2:])
        diagnostics["supported_feature_spread_xy"] = spread.tolist()
        if np.min(spread) < c["min_feature_xy_span_ratio"]:
            raise Reject("foreground_features_spatially_concentrated")
        det = float(np.linalg.det(affine[:, :2]))
        scale = math.sqrt(det) if det > 0 else 0.
        diagnostics["affine_scale"] = scale
        if not c["min_scale_step"] <= scale <= c["max_scale_step"]:
            raise Reject("affine_scale_inconsistent")
        warp = self._rasterize(previous, current, affine)
        preserved = warp.sum() / max(1., pmask.sum() * det)
        diagnostics["warped_area_retained_fraction"] = float(min(1., preserved))
        diagnostics["candidate_warp_mask_px"] = int(warp.sum())
        if warp.sum() < c["minimum_mask_px"] or preserved < c["min_retained_warp_area_fraction"]:
            raise Reject("target_warp_out_of_view_or_too_small", warp, "rgb_affine_before_raster_support_gate")
        return warp, old_xy[hit], new_xy[hit]

    def _geometry(self, previous, current, warp, old_uv, new_uv, diagnostics):
        c = self.cfg
        old = previous.frame
        diagnostics["stationary_hypothesis_scope"] = "one frame transition, requires current RGB and depth agreement"
        if old.pose is None or current.pose is None or old.intrinsics is None or current.intrinsics is None:
            raise Reject("camera_pose_or_calibrated_intrinsics_missing")
        if old.valid_depth is None or current.valid_depth is None:
            raise Reject("aligned_metric_depth_missing")
        old_inside, u0, v0 = _image_points(old.gray.shape, old_uv)
        new_inside, u1, v1 = _image_points(current.gray.shape, new_uv)
        has_data = old_inside & new_inside & old.valid_depth[v0, u0] & current.valid_depth[v1, u1]
        diagnostics["geometric_pairs_with_depth"] = int(has_data.sum())
        if has_data.sum() < c["min_geometrically_consistent_features"]:
            raise Reject("depth_pairs_insufficient")
        projected, predicted_z, world_valid = _project_unchanged(old, current, old_uv[has_data], old.depth[v0[has_data], u0[has_data]])
        position_error = np.linalg.norm(projected - new_uv[has_data], axis=1)
        depth_error = np.abs(current.depth[v1[has_data], u1[has_data]] - predicted_z)
        threshold = np.maximum(c["geometric_depth_tolerance_floor_m"], c["geometric_depth_tolerance_relative"] * predicted_z)
        compatible = world_valid & (position_error <= c["geometric_reprojection_max_px"]) & (depth_error <= threshold)
        diagnostics["geometric_projection_error_median_px"] = float(np.median(position_error[world_valid])) if world_valid.any() else None
        diagnostics["geometric_depth_error_median_m"] = float(np.median(depth_error[world_valid])) if world_valid.any() else None
        diagnostics["geometric_consistent_feature_count"] = int(compatible.sum())
        fraction = float(compatible.sum() / len(old_uv))
        diagnostics["geometric_consistent_feature_fraction"] = fraction
        if compatible.sum() < c["min_geometrically_consistent_features"] or fraction < c["min_geometrically_consistent_feature_fraction"]:
            raise Reject("static_world_hypothesis_inconsistent")
        # A 2D warp alone cannot handle changed depth or occlusion. Keep only
        # pixels near projected, depth-agreeing old foreground surface samples.
        yy, xx = np.nonzero(previous.mask & old.valid_depth)
        pixels, predicted_z, world_valid = _project_unchanged(old, current, np.column_stack((xx, yy)), old.depth[yy, xx])
        in_frame, u, v = _image_points(current.gray.shape, pixels)
        depth_error = np.abs(current.depth[v, u] - predicted_z)
        threshold = np.maximum(c["geometric_depth_tolerance_floor_m"], c["geometric_depth_tolerance_relative"] * predicted_z)
        agree = world_valid & in_frame & current.valid_depth[v, u] & (depth_error <= threshold)
        support_hits = np.zeros_like(warp, dtype=np.uint8)
        support_hits[v[agree], u[agree]] = 1
        diagnostics["dense_projection_hits"] = int(support_hits.sum())
        radius = c["geometric_support_pixel_radius"]
        kernel = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (2 * radius + 1, 2 * radius + 1))
        geometry_mask = cv2.dilate(support_hits, kernel).astype(bool) & warp & current.valid_depth
        frac = float(geometry_mask.sum() / max(1, warp.sum()))
        diagnostics["geometric_mask_retained_fraction"] = frac
        if geometry_mask.sum() < c["minimum_mask_px"] or frac < c["min_geometric_mask_fraction"]:
            raise Reject("projected_depth_support_disagrees_or_is_occluded")
        return geometry_mask

    def _record(self, method, meta, f, mask, is_detector, visual_valid, tracker_valid, status, reason, diagnostics):
        evidence = self.last_evidence[method]
        detector = self.last_detector
        bbox, center = _region(mask)
        latest_detector = detector.frame if detector is not None else None
        timestamp = evidence.source_s if evidence else None
        if mask is not None:
            metrics = depth_metrics(f, mask)
            if metrics:
                diagnostics.update(metrics)
        fraction = (
            float(f.valid_depth.sum() / f.support.sum())
            if f.valid_depth is not None and f.support.any() else None
        )
        return {
            "method": method,
            "frame_id": f.frame_id,
            "source_step": f.source_step,
            "source_time_s": f.source_s,
            "delivery_step": f.delivery_step,
            "delivery_time_s": f.delivery_s,
            "detector_scheduled": bool(meta.get("detection_scheduled")),
            "detector_valid": is_detector,
            "tracker_valid": tracker_valid,
            "prior_available": detector is not None,
            "prior_fresh": detector is not None and _age(f.delivery_s, latest_detector.source_s) <= self.cfg["visual_age_limit_s"],
            "current_rgb_valid": f.gray is not None,
            "current_depth_valid": fraction is not None and fraction >= self.cfg["depth_valid_ratio_min"],
            "current_depth_valid_fraction": fraction,
            "visual_valid": visual_valid,
            "visual_quality_status": status,
            "visual_reject_reason": reason,
            "visual_observation_age": _age(f.delivery_s, timestamp) if timestamp is not None else None,
            "visual_observation_age_s": _age(f.delivery_s, timestamp) if timestamp is not None else None,
            "evidence_frame_id": evidence.frame_id if evidence else None,
            "evidence_source_step": evidence.source_step if evidence else None,
            "evidence_source_time_s": timestamp,
            "evidence_delivery_step": evidence.delivery_step if evidence else None,
            "evidence_delivery_time_s": evidence.delivery_s if evidence else None,
            "last_detector_frame_id": latest_detector.frame_id if latest_detector else None,
            "last_detector_success_time": latest_detector.source_s if latest_detector else None,
            "last_detector_success_time_s": latest_detector.source_s if latest_detector else None,
            "last_detector_delivery_step": latest_detector.delivery_step if latest_detector else None,
            "last_detector_delivery_time_s": latest_detector.delivery_s if latest_detector else None,
            "mask_bbox_xywh": bbox,
            "mask_center_uv": center,
            "diagnostics": diagnostics,
        }, mask

    def _track(self, method, meta, f, detector_mask):
        diagnostics = {}
        previous = self.state[method]
        if previous:
            diagnostics["previous_track_frame_id"] = previous.frame.frame_id
            diagnostics["previous_track_source_step"] = previous.frame.source_step
            diagnostics["previous_track_source_time_s"] = previous.frame.source_s
            diagnostics["input_pair_interval_s"] = _age(f.source_s, previous.frame.source_s)
        if detector_mask is not None:
            state = State(f, detector_mask)
            self.last_evidence[method] = f
            self.last_failure[method] = None
            self.state[method] = state
            fresh = _age(f.delivery_s, f.source_s) <= self.cfg["visual_age_limit_s"]
            return self._record(
                method, meta, f, detector_mask, True, fresh, False,
                "detector_seed" if fresh else "rejected",
                None if fresh else "detector_source_expired_at_delivery", diagnostics,
            )
        if previous is None:
            diagnostics["preceding_rejection_reason"] = self.last_failure[method]
            reason = "awaiting_reinitialization" if self.last_failure[method] else "no_accepted_detector_initialization"
            return self._record(method, meta, f, None, False, False, False, "rejected", reason, diagnostics)
        warp = None
        try:
            if _age(f.delivery_s, previous.frame.source_s) > self.cfg["visual_age_limit_s"]:
                raise Reject("previous_track_source_expired_before_update")
            warp, old_uv, new_uv = self._flow(previous, f, diagnostics)
            mask = warp if method == "V1" else self._geometry(previous, f, warp, old_uv, new_uv, diagnostics)
        except (Reject, cv2.error) as error:
            reason = str(error) if isinstance(error, Reject) else "opencv_failure"
            diagnostics["opencv_failure"] = str(error) if isinstance(error, cv2.error) else None
            if isinstance(error, Reject) and error.proposal is not None:
                proposal, stage = error.proposal, error.proposal_stage
            else:
                proposal, stage = warp, "rgb_affine_before_rgbd_gate"
            if proposal is not None and proposal.any():
                # This snapshot is for offline rejection analysis only. It is
                # never installed as state, output, or evidence.
                self.rejected_proposals[method] = proposal.copy()
                diagnostics["rejected_proposal_stage"] = stage
            self.state[method] = None
            self.last_failure[method] = reason
            return self._record(method, meta, f, None, False, False, False, "rejected", reason, diagnostics)
        self.state[method] = State(f, mask)
        self.last_evidence[method] = f
        self.last_failure[method] = None
        return self._record(method, meta, f, mask, False, True, True, "tracker_update", None, diagnostics)

    def step(self, frame_meta, rgb_bgr, depth_m, support_mask, accepted_detector_mask_or_None):
        """One actual, causally delivered regular exposure in strict sample order."""
        self.rejected_proposals = {"V1": None, "V2": None}
        f = self._frame(frame_meta, rgb_bgr, depth_m, support_mask)
        mask = accepted_detector_mask_or_None
        if mask is not None:
            if not frame_meta.get("prediction_valid") or f.gray is None or mask.shape != f.gray.shape or not mask.any():
                raise ValueError("Detector-mask provenance or shape not accepted")
            mask = mask.astype(bool, copy=True)
            self.last_detector = State(f, mask)
            self.last_evidence["V0"] = f
        held = self.last_detector
        quality = depth_metrics(held.frame, held.mask) if held is not None else None
        ratio = quality["predicted_depth_valid_fraction"] if quality else None
        fresh = held is not None and _age(f.delivery_s, held.frame.source_s) <= self.cfg["visual_age_limit_s"]
        valid = fresh and ratio is not None and ratio >= self.cfg["depth_valid_ratio_min"]
        if held is None:
            held_status, reason = "rejected", "no_accepted_detector_initialization"
        elif not fresh:
            held_status, reason = "stale_detector_hold", "detector_source_expired"
        elif not valid:
            held_status, reason = "rejected", "detector_source_depth_insufficient"
        else:
            held_status, reason = ("detector_seed" if mask is not None else "fresh_detector_hold"), None
        v0 = self._record(
            "V0", frame_meta, f, held.mask if held else None, mask is not None, valid, False,
            held_status, reason, {"held_source_depth_valid_fraction": ratio}
        )
        return {"V0": v0, **{method: self._track(method, frame_meta, f, mask) for method in ("V1", "V2")}}
