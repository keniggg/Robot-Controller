"""One additional quality gate using contrast to the last delivered detector anchor."""
import math
import cv2
import numpy as np


def lab_bins(bgr, bins_per_channel):
    pixels = cv2.cvtColor(bgr, cv2.COLOR_BGR2LAB).astype(np.int32)
    discrete = (pixels * bins_per_channel) // 256
    return (discrete[:, :, 0] * bins_per_channel + discrete[:, :, 1]) * bins_per_channel + discrete[:, :, 2]


def distribution(samples, n, smooth_radius):
    hist = np.bincount(samples, minlength=n**3).astype(np.float64).reshape(n, n, n)
    smoothed = hist
    # Separable integer-neighborhood counts without cyclic hue or Lab edges.
    for axis in range(3):
        padding = [(0, 0)] * 3
        padding[axis] = (smooth_radius, smooth_radius)
        expanded = np.pad(smoothed, padding)
        combined = np.zeros_like(hist)
        for shift in range(2*smooth_radius + 1):
            cut = [slice(None)] * 3
            cut[axis] = slice(shift, shift+n)
            combined += expanded[tuple(cut)]
        smoothed = combined
    result = smoothed.ravel()
    return result / result.sum()


class RegionSupportQ2:
    """Static appearance reference. Only accepted detector messages can replace it."""

    def __init__(self, config):
        self.n = config["lab_bins_per_channel"]
        self.radius = config["histogram_smoothing_radius_bins"]
        self.min_pixels = config["minimum_reference_sample_pixels_per_class"]
        self.ring_divisor = config["context_radius_divisor"]
        self.guard = config["reference_boundary_guard_px"]
        self.odds = config["minimum_class_likelihood_ratio"]
        self.majority = config["minimum_majority_fraction"]
        if self.n < 2 or self.radius < 0 or self.min_pixels < 1 or self.ring_divisor <= 0 or self.guard < 1 or not (
                self.odds > 1.0 and self.majority == .50):
            raise ValueError("Invalid frozen regional-appearance configuration")
        self.target = None
        self.context = None
        self.anchor_status = "NO_DELIVERED_ANCHOR"
        self.anchor_stats = {}

    def _estimate(self, encoded, mask):
        pixels = encoded[mask]
        tp = self.target[pixels]
        cp = self.context[pixels]
        target = (tp > 0.0) & (tp >= self.odds * cp)
        context = (cp > 0.0) & (cp >= self.odds * tp)
        return {
            "supported_target_fraction": float(np.mean(target)),
            "supported_context_fraction": float(np.mean(context)),
            "unassigned_fraction": float(np.mean(~(target | context))),
            "area_px": int(pixels.size),
        }

    def anchor(self, rgb_bgr, accepted_detector_mask):
        mask = np.asarray(accepted_detector_mask, dtype=bool)
        if rgb_bgr.shape[:2] != mask.shape or rgb_bgr.dtype != np.uint8:
            raise ValueError("Detector anchor and RGB geometry differ")
        self.target = self.context = None
        self.anchor_stats = {}
        n_pixels = int(mask.sum())
        if n_pixels == 0:
            self.anchor_status = "EMPTY_DELIVERED_ANCHOR"
            return dict(anchor_status=self.anchor_status)
        boundary = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (2*self.guard+1, 2*self.guard+1))
        boundary_area = cv2.dilate(mask.astype(np.uint8), boundary).astype(bool)
        interior = cv2.erode(mask.astype(np.uint8), boundary).astype(bool)
        outer_radius = max(self.guard+1, math.ceil(math.sqrt(n_pixels) / self.ring_divisor))
        ellipse = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (2*outer_radius+1, 2*outer_radius+1))
        ring = cv2.dilate(mask.astype(np.uint8), ellipse).astype(bool) & ~boundary_area
        count_in, count_ring = int(interior.sum()), int(ring.sum())
        self.anchor_stats = dict(anchor_interior_pixels=count_in, anchor_ring_pixels=count_ring,
                                 anchor_ring_radius_px=outer_radius)
        if min(count_in, count_ring) < self.min_pixels:
            self.anchor_status = "REFERENCE_CLASS_TOO_SMALL"
            return dict(anchor_status=self.anchor_status, **self.anchor_stats)
        encoded = lab_bins(rgb_bgr, self.n)
        self.target = distribution(encoded[interior], self.n, self.radius)
        self.context = distribution(encoded[ring], self.n, self.radius)
        own = self._estimate(encoded, interior)
        rival = self._estimate(encoded, ring)
        self.anchor_stats.update(anchor_target_fraction=own["supported_target_fraction"],
                                 anchor_context_fraction=rival["supported_context_fraction"])
        if min(self.anchor_stats["anchor_target_fraction"], self.anchor_stats["anchor_context_fraction"]) <= self.majority:
            self.target = self.context = None
            self.anchor_status = "REFERENCE_CLASSES_INSUFFICIENTLY_SEPARABLE"
        else:
            self.anchor_status = "REFERENCE_AVAILABLE"
        return dict(anchor_status=self.anchor_status, **self.anchor_stats)

    def evaluate(self, rgb_bgr, candidate_mask):
        base = dict(anchor_status=self.anchor_status, **self.anchor_stats)
        if candidate_mask is None or not np.any(candidate_mask):
            return dict(status="UNKNOWN", reason="NO_CURRENT_CANDIDATE", **base)
        if self.target is None:
            return dict(status="UNKNOWN", reason=self.anchor_status, **base)
        mask = np.asarray(candidate_mask, dtype=bool)
        if rgb_bgr.shape[:2] != mask.shape or rgb_bgr.dtype != np.uint8:
            raise ValueError("Tracked candidate and RGB geometry differ")
        evidence = self._estimate(lab_bins(rgb_bgr, self.n), mask)
        if evidence["supported_target_fraction"] > self.majority:
            status, reason = "VALID", "TARGET_APPEARANCE_MAJORITY"
        elif evidence["supported_context_fraction"] > self.majority:
            status, reason = "REJECTED", "CONTEXT_APPEARANCE_MAJORITY"
        else:
            status, reason = "UNKNOWN", "NO_REGIONAL_MAJORITY_EVIDENCE"
        return dict(status=status, reason=reason, **evidence, **base)
