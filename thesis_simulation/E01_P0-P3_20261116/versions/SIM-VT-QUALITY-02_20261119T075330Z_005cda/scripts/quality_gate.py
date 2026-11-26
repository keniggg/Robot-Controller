"""Observation-only coverage-risk state machine on frozen tracker masks."""
from dataclasses import dataclass

import cv2
import numpy as np

EDGES = ("left", "right", "top", "bottom")


def color_codes(bgr, step):
    q = bgr.astype(np.int32) // step
    return q[..., 0] + q[..., 1] * 8 + q[..., 2] * 64


def margins(mask):
    v, u = np.nonzero(mask)
    if not len(u):
        return {}
    h, w = mask.shape
    return dict(zip(EDGES, (int(u.min()), int(w - 1 - u.max()), int(v.min()), int(h - 1 - v.max()))))


def edge_distances(u, v, width, height):
    return u, width - 1 - u, v, height - 1 - v


def world_to_previous(u, v, z, current, previous):
    """Archived optical-frame alignment under one-step stationary support."""
    k = current["camera_intrinsics"]
    new, old = current["camera_pose"], previous["camera_pose"]
    x = (u - k["cx"]) * z / k["fx"]
    y = (v - k["cy"]) * z / k["fy"]
    points = np.column_stack((x, y, z))
    old_r, new_r = np.array(old["R_world_from_optical"]), np.array(new["R_world_from_optical"])
    delta = np.array(new["position_m"]) - np.array(old["position_m"])
    old_points = (points @ new_r.T + delta) @ old_r
    f = previous["camera_intrinsics"]
    zz = old_points[:, 2]
    valid = np.isfinite(old_points).all(axis=1) & (zz > 0)
    safe = np.where(valid, zz, 1.0)
    return old_points[:, 0] * f["fx"] / safe + f["cx"], old_points[:, 1] * f["fy"] / safe + f["cy"], valid


def components_at_least(candidate, min_px):
    n, marks, stats, _ = cv2.connectedComponentsWithStats(np.ascontiguousarray(candidate, dtype=np.uint8), connectivity=8)
    keep = np.arange(n) != 0
    keep &= stats[:, cv2.CC_STAT_AREA] >= min_px
    return keep[marks]


def outside_components(depth, observed_support, binary, code, palette, cfg):
    """Find independent foreground-like RGB-D support in a bounded exterior annulus."""
    core = binary & observed_support
    if not core.any() or palette is None:
        return np.zeros_like(binary)
    distance, index = cv2.distanceTransformWithLabels(
        np.ascontiguousarray(~core, dtype=np.uint8), cv2.DIST_L2, 5, labelType=cv2.DIST_LABEL_PIXEL)
    reference = np.full(int(index.max()) + 1, np.nan, dtype=np.float32)
    reference[index[core]] = depth[core]
    baseline = reference[index]
    compare = (distance <= cfg["outside_annulus_px"]) & ~binary & observed_support & palette[code]
    depth_compat = np.abs(depth - baseline) <= np.maximum(
        cfg["axial_depth_difference_floor_m"], cfg["axial_depth_difference_fraction"] * baseline)
    return components_at_least(compare & depth_compat, cfg["minimum_connected_component_pixels"])


def evaluate_edges(candidate, depth, current, previous, current_margins, previous_margins, history, cfg):
    counts = {e: 0 for e in EDGES}
    outside_previous = {e: 0 for e in EDGES}
    inward = {e: None for e in EDGES}
    clearance = {e: None for e in EDGES}
    if previous is None or not previous_margins or not current_margins:
        return counts, outside_previous, inward, clearance, [], 0
    v, u = np.nonzero(candidate)
    z = depth[v, u]
    pu, pv, valid = world_to_previous(u, v, z, current, previous)
    h, w = candidate.shape
    now_d = edge_distances(u, v, w, h)
    old_d = edge_distances(pu, pv, w, h)
    good_edges = []
    old_union = np.zeros(len(u), dtype=bool)
    gap = cfg["minimum_inward_displacement_px"]
    for e, n, p in zip(EDGES, now_d, old_d):
        clearance[e] = current_margins[e] - previous_margins[e]
        on_edge_side = (n < current_margins[e]) & valid
        if on_edge_side.any():
            inward[e] = float(np.median((n - p)[on_edge_side]))
        coherent = on_edge_side & (n - p >= gap)
        counts[e] = int(np.count_nonzero(coherent))
        out_on_edge = coherent & (p < 0.0)
        if e in history and clearance[e] >= gap and counts[e] >= cfg["minimum_connected_component_pixels"]:
            # Preserve adjacency after selecting the specific edge direction.
            edge_pixels = np.zeros_like(candidate)
            edge_pixels[v[coherent], u[coherent]] = True
            supported = components_at_least(edge_pixels, cfg["minimum_connected_component_pixels"])
            counts[e] = int(supported.sum())
            out_on_edge &= supported[v, u]
            if counts[e] >= cfg["minimum_connected_component_pixels"]:
                good_edges.append(e)
        outside_previous[e] = int(np.count_nonzero(out_on_edge))
        old_union |= out_on_edge
    return counts, outside_previous, inward, clearance, good_edges, int(old_union.sum())


@dataclass
class Episode:
    palette: object = None
    seen_edges: object = None
    previous_meta: object = None
    previous_margin: object = None
    previous_area: object = None
    previous_active: object = None
    pending: bool = False
    hard_rejected: bool = False
    last_detector_frame: object = None
    last_detector_source_step: object = None
    last_detector_delivery_step: object = None


class Gate:
    def __init__(self, cfg):
        self.cfg = cfg
        self.by_method = {m: Episode(seen_edges=set(), previous_active=set()) for m in cfg["methods"]}

    def step(self, mode, row, f, bgr, depth, support, mask):
        cfg = self.cfg
        e = self.by_method[mode]
        if mask is None:
            mask = np.zeros(depth.shape, dtype=bool)
        usable_depth = support & np.isfinite(depth) & (depth >= cfg["depth_min_m"]) & (depth <= cfg["depth_max_m"])
        rgb = color_codes(bgr, cfg["color_bin_width_uint8"])
        source = row["evidence_source_step"]
        arrival = row["evidence_delivery_step"]
        current_delivery = f["delivery_step"]
        if source is not None and not source <= arrival <= current_delivery:
            raise ValueError("Future tracker evidence")
        age = round((current_delivery - source) * cfg["dt_s"], 9) if source is not None else None
        if age != (round(row["visual_observation_age"], 9) if row["visual_observation_age"] is not None else None):
            raise ValueError("Archive evidence age differs")
        current_margin = margins(mask)
        q0 = "VALID" if row["visual_valid"] and mask.any() else "REJECTED"
        seed = (q0 == "VALID" and row["detector_valid"] and f["accepted_detector_anchor"]
                and row["evidence_kind"] == "detector" and source == f["source_step"])
        if row["detector_valid"] and not seed:
            raise ValueError("Frozen detector anchor does not match the approved exposure")
        had_pending = e.pending
        if seed:
            e.palette = np.bincount(rgb[mask & usable_depth], minlength=512) > 0
            e.seen_edges.clear()
            e.previous_active.clear()
            e.pending = e.hard_rejected = False
            e.last_detector_frame = f["frame_id"]
            e.last_detector_source_step = source
            e.last_detector_delivery_step = current_delivery
        det_age = round((current_delivery - e.last_detector_source_step) * cfg["dt_s"], 9) if e.last_detector_source_step is not None else None
        if q0 != "VALID":
            q_age, age_reason = "REJECTED", "underlying_gate_not_valid"
        elif age is None or age > cfg["visual_age_s"]:
            q_age, age_reason = "REJECTED", "current_visual_evidence_stale"
        elif det_age is None or det_age > cfg["visual_age_s"]:
            q_age, age_reason = "REJECTED", "last_legal_detector_anchor_stale"
        else:
            q_age, age_reason = "VALID", None
        past_touch = sorted(e.seen_edges)
        current_touch = [k for k in EDGES if k in current_margin and current_margin[k] <= cfg["border_contact_band_px"]]
        candidates = outside_components(depth, usable_depth, mask, rgb, e.palette, cfg)
        prev = e.previous_meta if not seed else None
        counts, outside, pose, gaps, active, old_support_count = evaluate_edges(
            candidates, depth, f, prev, current_margin, e.previous_margin, e.seen_edges, cfg)
        if seed:
            q1, reason = "VALID", "genuine_frozen_detector_reacquire" if had_pending else "genuine_frozen_detector_anchor"
        elif q0 != "VALID" or age is None or age > cfg["visual_age_s"]:
            e.pending = e.hard_rejected = True
            q1, reason = "REJECTED", "underlying_gate_not_valid_or_stale"
        elif active:
            corroboration = bool(set(active) & e.previous_active) or any(
                outside[edge] >= cfg["minimum_connected_component_pixels"] for edge in active)
            e.hard_rejected = e.hard_rejected or corroboration
            e.pending = True
            q1 = "REJECTED" if e.hard_rejected else "UNCERTAIN"
            reason = "reveal_risk_corroborated" if corroboration else "unresolved_border_reveal_candidate"
        elif e.pending:
            q1, reason = ("REJECTED" if e.hard_rejected else "UNCERTAIN"), "await_genuine_detector_reacquire"
        else:
            q1, reason = "VALID", "no_admitted_coverage_risk_cue"
        e.seen_edges.update(current_touch)
        area = int(mask.sum())
        scale = row.get("diagnostics", {}).get("affine_scale")
        expected_area = e.previous_area * scale ** 2 if e.previous_area is not None and scale is not None and not seed else None
        feats = {
            "border_margins_px": current_margin,"historical_edge_touch":past_touch,"current_edge_touch":current_touch,
            "reveal_active_edges":active,"outside_support_pixels":int(candidates.sum()),
            "old_outside_support_pixels":old_support_count,"prior_frustum_support_px_by_edge":outside,
            "pose_inward_median_px_by_edge":pose,"independent_support_px_by_edge":counts,"candidate_gaps":gaps,
            "mask_area_px":area, "previous_mask_area_px":e.previous_area, "expected_area_from_local_scale_px": expected_area,
            "local_area_model_unexplained_px":float(area-expected_area) if expected_area is not None else None,
            "offmask_support_fraction_of_track_area":float(candidates.sum()/area) if area else None,
            "previous_regular_frame_id":e.previous_meta["frame_id"] if e.previous_meta else None,
            "paired_source_motion_is_only_camera_geometry":True,
        }
        e.previous_meta, e.previous_margin, e.previous_area = f, current_margin, area
        e.previous_active = set(active)
        return {
            "q0_state":q0,"q_age_state":q_age,"q1_state":q1,"q1_reason":reason,"q_age_reason":age_reason,
            "all_reject_state":"REJECTED","pending_reacquire":e.pending,
            "reacquire_stage":"PENDING_REACQUIRE" if e.pending else None,
            "last_detector_anchor_frame":e.last_detector_frame,"last_detector_anchor_age_s":det_age,
            "last_detector_anchor_delivery_step":e.last_detector_delivery_step,
            "features":feats,
        }, candidates
