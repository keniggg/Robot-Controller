"""Float64 anchor-to-reference affine state, with frozen nearest-neighbor rasterization."""
import cv2
import numpy as np


class ReferenceChainError(ValueError):
    """An unverified edge cannot advance the observation state."""


def _homogeneous(affine):
    matrix = np.asarray(affine, dtype=np.float64)
    if matrix.shape == (2, 3):
        matrix = np.vstack((matrix, (0., 0., 1.)))
    if (matrix.shape != (3, 3) or not np.isfinite(matrix).all()
            or not np.array_equal(matrix[2], (0., 0., 1.))):
        raise ReferenceChainError("invalid_affine_transform")
    return matrix


def cumulative_transform(reference_to_current, anchor_to_reference):
    return _homogeneous(_homogeneous(reference_to_current) @ _homogeneous(anchor_to_reference))


def render_anchor(anchor_bool, anchor_to_current, shape):
    """Use a forward pixel map. OpenCV performs inverse lookup internally."""
    if anchor_bool.ndim != 2 or anchor_bool.dtype != np.bool_:
        raise ReferenceChainError("invalid_anchor_raster")
    height, width = shape
    return cv2.warpAffine(
        anchor_bool.astype(np.uint8), _homogeneous(anchor_to_current)[:2],
        (width, height), flags=cv2.INTER_NEAREST,
        borderMode=cv2.BORDER_CONSTANT, borderValue=0,
    ).astype(bool)


class AffineChain:
    """One admitted detector anchor plus the map for the actual reference frame."""

    def __init__(self):
        self.clear()

    def clear(self):
        self.anchor_frame_id = None
        self.reference_frame_id = None
        self.anchor_mask = None
        self.matrix = None

    def reset(self, frame_id, anchor_mask):
        if anchor_mask.ndim != 2 or anchor_mask.dtype != np.bool_ or not anchor_mask.any():
            raise ReferenceChainError("invalid_anchor_raster")
        self.anchor_frame_id = self.reference_frame_id = frame_id
        self.anchor_mask = anchor_mask.copy()
        self.matrix = np.eye(3, dtype=np.float64)

    def propose(self, reference_id, frame_id, affine, shape):
        if reference_id is None or reference_id != self.reference_frame_id or frame_id <= reference_id:
            raise ReferenceChainError("missing_or_inconsistent_accepted_reference")
        candidate = cumulative_transform(affine, self.matrix)
        return render_anchor(self.anchor_mask, candidate, shape), candidate

    def commit(self, frame_id, candidate):
        if self.reference_frame_id is None or frame_id <= self.reference_frame_id:
            raise ReferenceChainError("cannot_commit_out_of_order_reference")
        self.matrix = _homogeneous(candidate).copy()
        self.reference_frame_id = frame_id


def causal_tracker(tracker_with_hook):
    """Bind the one changed raster call while inheriting the rest of the tracker."""
    base = tracker_with_hook.TrackerSuite
    reject = tracker_with_hook.Reject

    class CumulativeTracker(base):
        def __init__(self, config):
            super().__init__(config)
            self.chains = {method: AffineChain() for method in self.state}
            self.transform_events = {method: None for method in self.state}
            self._step_context = None

        def _observe_affine(self, affine):
            _, event = self._step_context
            event["H_reference_to_current"] = np.asarray(affine, dtype=np.float64).tolist()

        def _rasterize(self, previous, current, affine):
            method, event = self._step_context
            try:
                raster, matrix = self.chains[method].propose(
                    previous.frame.frame_id, current.frame_id, affine, current.gray.shape)
            except ReferenceChainError as error:
                event["chain_error"] = str(error)
                raise reject("anchor_transform_reference_chain_broken") from error
            event["C_anchor_to_current"] = matrix.tolist()
            event["transform_valid"] = True
            event["pre_depth_warp_pixels"] = int(raster.sum())
            return raster

        def _track(self, method, meta, frame, detector_mask):
            chain = self.chains[method]
            previous = self.state[method]
            anchor = self.last_detector.frame if self.last_detector else None
            previous_id = previous.frame.frame_id if previous else None
            event = {
                "transform_from_frame_id": previous_id if detector_mask is None else None,
                "transform_to_frame_id": frame.frame_id,
                "reference_frame_id": previous_id,
                "detector_anchor_frame_id": anchor.frame_id if anchor else None,
                "detector_anchor_source_step": anchor.source_step if anchor else None,
                "detector_anchor_source_time_s": anchor.source_s if anchor else None,
                "detector_anchor_delivery_step": anchor.delivery_step if anchor else None,
                "detector_anchor_delivery_time_s": anchor.delivery_s if anchor else None,
                "transform_type": "partial_affine_similarity" if detector_mask is None else "detector_reset",
                "H_reference_to_current": None,
                "C_anchor_to_current": None,
                "transform_valid": False,
                "anchor_reset": detector_mask is not None,
                "state_installed": False,
            }
            self._step_context = method, event
            try:
                row, mask = super()._track(method, meta, frame, detector_mask)
            finally:
                self._step_context = None
            if detector_mask is not None:
                chain.reset(frame.frame_id, detector_mask)
                event["C_anchor_to_current"] = chain.matrix.tolist()
            elif self.state[method] is None:
                chain.clear()
            else:
                matrix = event["C_anchor_to_current"]
                if matrix is None:
                    raise AssertionError("Tracker admitted a frame without a verified affine chain")
                chain.commit(frame.frame_id, matrix)
            event["state_installed"] = self.state[method] is not None
            event["installed_reference_frame_id"] = chain.reference_frame_id
            event["post_depth_mask_pixels"] = int(mask.sum()) if mask is not None else None
            event["post_depth_history_scope"] = (
                "legacy current depth filter with previous filtered state; anchor warp can change intersection"
                if method == "V2" else None
            )
            self.transform_events[method] = event
            return row, mask

    return CumulativeTracker
