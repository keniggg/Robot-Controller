"""Image identity evidence bound to one actual pre-motion reference.

This module supplies neither geometry nor permission to move. Callers still
own the measured support, unique target, frame freshness and lease checks.
"""
from dataclasses import dataclass, field
import hashlib

import cv2
import numpy as np

from .rgb_observation_handoff import HandoffPolicy, _appearance, _mask


def _immutable(value):
    value = np.ascontiguousarray(value)
    return np.frombuffer(value.tobytes(), dtype=value.dtype).reshape(value.shape)


def _sha(value):
    return hashlib.sha256(np.ascontiguousarray(value).tobytes()).hexdigest()


@dataclass(frozen=True)
class ArrivalRgbReference:
    source_ns: int
    source_id: str
    rgb_sha256: str
    mask_sha256: str
    bgr: np.ndarray = field(repr=False, compare=False)
    mask: np.ndarray = field(repr=False, compare=False)
    histogram: np.ndarray = field(repr=False, compare=False)
    contour: np.ndarray = field(repr=False, compare=False)


def freeze_arrival_rgb_reference(reference):
    """Copy only the exact source already qualified by the executing owner."""
    rgb = np.asarray(reference['bgr'])
    ns = reference['source_stamp_ns']
    if (type(ns) is not int or ns <= 0 or rgb.dtype != np.uint8
            or rgb.ndim != 3 or rgb.shape[2] != 3
            or rgb.shape[0]*rgb.shape[1] > 1048576):
        raise ValueError('arrival_rgb_reference_invalid')
    mask = _mask(reference['mask'], rgb.shape[:2])
    histogram, contour = _appearance(rgb, mask)
    if (_sha(rgb) != reference['source_rgb_sha256']
            or _sha(mask) != reference['refined_mask_sha256']
            or not np.array_equal(histogram, reference['histogram'])
            or not np.array_equal(contour, reference['contour'])):
        raise ValueError('arrival_rgb_reference_source_mismatch')
    return ArrivalRgbReference(ns, str(reference['source_id']), _sha(rgb), _sha(mask),
        *(_immutable(a) for a in (rgb, mask, histogram, contour)))


class ArrivalRgbIdentityMismatch(ValueError):
    def __init__(self, reason, evidence):
        super().__init__(reason)
        self.identity_evidence = evidence


def assess_arrival_rgb_identity(rgb, mask, histogram, contour, *,
        reference=None, source_ns=None, rgb_valid=None):
    """Keep the original appearance branch; alternate evidence is explicit."""
    mask = _mask(mask, rgb.shape[:2])
    current_histogram, current_contour = _appearance(rgb, mask)
    colour = float(np.sqrt(max(0., 1.-np.sum(np.sqrt(current_histogram*histogram)))))
    shape = float(cv2.matchShapes(contour, current_contour, cv2.CONTOURS_MATCH_I1, 0.))
    policy = HandoffPolicy()
    audit = dict(qualified=False, method='none', colour_distance=colour,
        contour_distance=shape, maximum_colour_distance=policy.max_colour_distance,
        maximum_contour_distance=policy.max_contour_distance,
        current_source_stamp_ns=source_ns, current_mask_sha256=_sha(mask),
        metric_geometry_authority=False, motion_authorized=False)
    if (np.isfinite(colour+shape) and colour <= policy.max_colour_distance
            and shape <= policy.max_contour_distance):
        audit.update(qualified=True, method='original_colour_and_shape')
        return audit
    audit['reason'] = 'original_appearance_mismatch'
    if (not np.isfinite(colour+shape) or shape > policy.max_contour_distance
            or colour <= policy.max_colour_distance or reference is None):
        return audit
    if (not isinstance(reference, ArrivalRgbReference)
            or type(source_ns) is not int or source_ns <= reference.source_ns
            or not np.array_equal(histogram, reference.histogram)
            or not np.array_equal(contour, reference.contour)):
        audit['reason'] = 'frozen_rgb_reference_binding_invalid'
        return audit
    audit.update(reference_source_stamp_ns=reference.source_ns,
        reference_source_id=reference.source_id,
        reference_rgb_sha256=reference.rgb_sha256,
        reference_mask_sha256=reference.mask_sha256)
    if (rgb_valid is not None and (rgb_valid.shape != mask.shape
            or np.any((mask != 0) & ~rgb_valid))):
        audit['reason'] = 'current_instance_contains_unobserved_rgb'
        return audit
    # Marginalize only L from the unchanged smoothed LAB histogram. This is
    # additional chroma evidence, not a rewritten successful LAB distance.
    chroma = float(np.sqrt(max(0., 1.-np.sum(np.sqrt(
        current_histogram.sum(axis=0)*reference.histogram.sum(axis=0))))))
    audit.update(chroma_distance=chroma, maximum_chroma_distance=policy.max_colour_distance)
    if not np.isfinite(chroma) or chroma > policy.max_colour_distance:
        audit['reason'] = 'chroma_mismatch'
        return audit
    # The texture verifier stays fail-closed until its independent full-patch
    # correspondence and spatial-distribution policy is approved and supplied.
    audit['reason'] = 'texture_evidence_not_qualified'
    return audit


def require_arrival_rgb_identity(reason, *args, **kwargs):
    audit = assess_arrival_rgb_identity(*args, **kwargs)
    if not audit['qualified']:
        raise ArrivalRgbIdentityMismatch(reason, audit)
    return audit
