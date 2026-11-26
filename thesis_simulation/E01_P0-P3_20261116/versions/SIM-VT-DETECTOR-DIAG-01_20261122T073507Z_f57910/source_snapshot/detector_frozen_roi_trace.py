"""Observe the frozen single-image Ultralytics segmentation call without altering acceptance."""
from contextlib import ExitStack
import inspect
import sys
from unittest.mock import patch

import numpy as np


def _array(value):
    return value.detach().cpu().numpy().copy()


def _require(condition, reason):
    if not condition:
        raise RuntimeError(reason)


class FrozenTrace:
    """Same-call decoded predictions, NMS IDs, masks and frozen wrapper acceptance."""

    def __init__(self, detector):
        self.detector = detector
        self.wrapper = detector.delegate
        self.arrays = {}
        self.nms_trace = None
        self.seg_trace = None
        self.mask_trace = None
        self.wrapper_trace = None
        self.wrapper_masks = {}
        self.selection = None
        self.patches = ExitStack()

    def __enter__(self):
        from ultralytics.models.yolo.segment.predict import SegmentationPredictor
        from ultralytics.utils import nms, ops
        self.original_nms = nms.non_max_suppression
        self.original_construct = SegmentationPredictor.construct_result
        self.original_instance = self.wrapper._instance_mask
        self.original_candidates = self.wrapper._result_candidates
        self.original_choose = self.wrapper._choose_candidate
        self.patches.enter_context(patch.object(nms, "non_max_suppression", self._nms))
        self.patches.enter_context(patch.object(SegmentationPredictor, "construct_result",
                                               lambda *args, **kwargs: self._construct(*args, **kwargs)))
        for name in ("process_mask", "process_mask_native"):
            native = getattr(ops, name)
            def traced(*args, _native=native, _name=name, **kwargs):
                result = _native(*args, **kwargs)
                _require(self.mask_trace is None, "Unexpected multiple prototype mask calls")
                self.mask_trace = {"method": _name, "shape_nhw": list(result.shape),
                                   "pixels_per_nms_box": _array(result.count_nonzero(dim=(-2, -1))).tolist()}
                return result
            self.patches.enter_context(patch.object(ops, name, traced))
        self.patches.enter_context(patch.object(self.wrapper, "_instance_mask", self._instance))
        self.patches.enter_context(patch.object(self.wrapper, "_result_candidates", self._candidates))
        self.patches.enter_context(patch.object(self.wrapper, "_choose_candidate", self._choose))
        return self

    def __exit__(self, *args):
        return self.patches.__exit__(*args)

    def _nms(self, *args, **kwargs):
        _require(self.nms_trace is None, "Expected exactly one native NMS call per image")
        bound = inspect.signature(self.original_nms).bind(*args, **kwargs)
        bound.apply_defaults()
        b = bound.arguments
        prediction = b["prediction"]
        if isinstance(prediction, (list, tuple)):
            prediction = prediction[0]
        nc = b["nc"]
        _require(prediction.ndim == 3 and prediction.shape[0] == 1 and prediction.shape[1] > 4 + nc
                 and nc == 1 and prediction.shape[-1] != 6 and not b["end2end"] and not b["rotated"],
                 "Unrecognized or unsupported pre-NMS frozen segmentation layout")
        _require(not b["multi_label"] and not b["labels"] and b["conf_thres"] == .50 and b["iou_thres"] == .45,
                 "Frozen confidence, IoU or NMS mode changed")
        _require(not b["return_idxs"], "Feature-index caller is outside the frozen detector contract")
        # The native NMS mutates box channels in-place. Capture only pre-mutation
        # boxes and class channels, then invoke the same NMS exactly once.
        decoded = _array(prediction[0, :4 + nc, :].T)
        xywh, scores = decoded[:, :4].copy(), decoded[:, 4:].copy()
        _require(np.isfinite(scores).all() and np.min(scores) >= 0 and np.max(scores) <= 1,
                 "Unexpected channel values in post-sigmoid class confidence")
        ids = np.arange(len(scores), dtype=np.int64)
        top_class = scores.argmax(axis=1).astype(np.int64)
        top_prob = scores.max(axis=1)
        finite = np.isfinite(xywh).all(axis=1) & (xywh[:, 2:] > 0).all(axis=1)
        conf_pass = top_prob > b["conf_thres"]
        class_pass = np.isin(top_class, b["classes"]) if b["classes"] is not None else np.ones(len(ids), dtype=bool)
        admitted = ids[conf_pass & class_pass]
        # Read the installed function's own indices. This option changes index
        # bookkeeping only, and the native lists alone are returned upstream.
        b["return_idxs"] = True
        outputs, selected_ids = self.original_nms(*bound.args, **bound.kwargs)
        kept = _array(selected_ids[0]).reshape(-1).astype(np.int64)
        output_box_score_class = _array(outputs[0])[:, :6]
        _require(np.isin(kept, admitted).all() and len(kept) == len(output_box_score_class),
                 "Native NMS index receipt does not match recorded candidates")
        _require(np.array_equal(output_box_score_class[:, 4], top_prob[kept])
                 and np.array_equal(output_box_score_class[:, 5], top_class[kept]),
                 "Native NMS rows do not match confidence/class by index")
        # An excess tied score could make truncation identity unknowable without
        # tracing sort. It is excluded for this single image by the check below.
        _require(len(admitted) <= b["max_nms"] and len(kept) < b["max_det"],
                 "Unexpected candidate limit hit; the trace cannot certify pruning stage")
        nms_in = conf_pass & class_pass
        self.arrays.update(candidate_index=ids, candidate_xywh_model_px=xywh, class_probabilities=scores,
                           class_id=top_class, finite_decode=finite, confidence_pass=conf_pass,
                           class_pass=class_pass, nms_limit_pass=nms_in, nms_kept_ids=kept,
                           nms_kept_xyxy_conf_class_model_px=output_box_score_class)
        self.nms_trace = {
            "raw_tensor_shape_bcn": list(prediction.shape), "class_count": nc,
            "class_scores": "decoded post-sigmoid scores; no independent objectness channel",
            "engine_classes": list(b["classes"]) if b["classes"] is not None else None,
            "confidence_threshold_strict_gt": b["conf_thres"], "iou_threshold": b["iou_thres"],
            "nms_backend": "torchvision.ops.nms" if "torchvision" in sys.modules else "ultralytics.utils.nms.TorchNMS.nms",
            "decoded_rows": len(ids), "finite_positive_area_rows": int(finite.sum()),
            "max_class_probability": float(top_prob.max()),
            "after_conf": int(conf_pass.sum()), "after_engine_class_filter": int(nms_in.sum()),
            "after_nms": len(kept), "nms_discarded": int(nms_in.sum()) - len(kept),
            "max_nms_limit": b["max_nms"], "max_det_limit": b["max_det"],
            "confidence_pass_ids": ids[conf_pass].tolist(), "nms_input_ids": admitted.tolist(),
            "nms_kept_ids": kept.tolist(),
        }
        return outputs

    def _construct(self, instance, pred, img, orig_img, img_path, proto):
        _require(self.seg_trace is None and self.nms_trace is not None, "Untracked segmentation result")
        actual_shape = tuple(img.shape[2:])
        local_shape = tuple(orig_img.shape[:2])
        _require(len(actual_shape) == 2 and len(local_shape) == 2, "Invalid raster sizes")
        local_h, local_w = local_shape
        gain = min(actual_shape[0] / local_h, actual_shape[1] / local_w)
        pad_x = round((actual_shape[1] - round(local_w * gain)) / 2 - .1)
        pad_y = round((actual_shape[0] - round(local_h * gain)) / 2 - .1)
        raw = self.arrays["candidate_xywh_model_px"]
        xyxy = np.column_stack((raw[:, :2] - raw[:, 2:] / 2, raw[:, :2] + raw[:, 2:] / 2))
        xyxy[:, 0::2] = (xyxy[:, 0::2] - pad_x) / gain
        xyxy[:, 1::2] = (xyxy[:, 1::2] - pad_y) / gain
        bounded = xyxy.copy()
        bounded[:, 0::2] = np.clip(bounded[:, 0::2], 0, local_w)
        bounded[:, 1::2] = np.clip(bounded[:, 1::2], 0, local_h)
        self.arrays.update(candidate_xyxy_local_unclipped=xyxy, candidate_xyxy_local_clipped=bounded)
        result = self.original_construct(instance, pred, img, orig_img, img_path, proto)
        nms_ids = self.arrays["nms_kept_ids"]
        counts = self.mask_trace["pixels_per_nms_box"] if self.mask_trace else []
        _require(len(counts) == len(nms_ids), "Prototype generation not traceable to NMS indices")
        mask_keep = np.array(counts, dtype=np.int64) > 0
        if getattr(instance, "_feats", None) is not None:
            raise RuntimeError("Native feature tracking is outside the frozen detector scope")
        segment_keep = nms_ids[mask_keep]
        actual_results = _array(result.boxes.data)
        _require(len(segment_keep) == len(actual_results), "Native mask filter output count changed")
        _require(np.allclose(actual_results[:, :4], bounded[segment_keep], rtol=1e-5, atol=2e-4),
                 "Observed resized boxes disagree with native coordinate transform")
        self.arrays.update(seg_nonempty_mask=mask_keep, segment_kept_ids=segment_keep,
                           result_xyxy_conf_class_local_px=actual_results)
        self.seg_trace = {
            "requested_imgsz": list(instance.imgsz), "actual_detector_raster_hw": list(actual_shape),
            "received_raster_hw": list(local_shape), "resize_gain": gain, "letterbox_offset_xy": [pad_x, pad_y],
            "retina_masks": bool(instance.args.retina_masks), "rect_requested": bool(instance.args.rect),
            "after_nonempty_native_masks": len(segment_keep), "absolute_bbox_remapping_verified": True,
            "segmentation_kept_ids": segment_keep.tolist(), "prototype_operation": self.mask_trace,
        }
        return result

    def _instance(self, result, index, image_shape):
        instance = self.original_instance(result, index, image_shape)
        _require(index not in self.wrapper_masks, "Repeated mask in single-image wrapper")
        self.wrapper_masks[index] = int(np.count_nonzero(instance)) if instance is not None else None
        return instance

    def _candidates(self, result, image_shape):
        candidates = self.original_candidates(result, image_shape)
        _require(self.wrapper_trace is None and self.seg_trace is not None, "Untracked native-to-wrapper result")
        detail = []
        boxes = self.arrays["result_xyxy_conf_class_local_px"]
        ids = self.arrays["segment_kept_ids"]
        preserved = {c["instance_index"]: c for c in candidates}
        for i, box in enumerate(boxes):
            candidate = preserved.get(i)
            label_id = int(box[5])
            label = self.wrapper._class_name(result.names, label_id)
            detail.append({
                "native_anchor_index": int(ids[i]), "result_index": i, "class_id": label_id, "class_name": label,
                "confidence": float(box[4]), "bbox_xyxy_received_raster": box[:4].tolist(),
                "wrapper_class_allowed": not self.wrapper.target_classes or label.lower() in self.wrapper.target_classes,
                "wrapper_restored_mask_pixels": self.wrapper_masks.get(i),
                "wrapper_candidate_present": candidate is not None,
                "wrapper_candidate_mask_consistent": bool(candidate["mask_consistent"]) if candidate else None,
                "wrapper_bbox_xywh_received_raster": list(candidate["bbox"]) if candidate else None,
            })
        self.wrapper_trace = detail
        return candidates

    def _choose(self, candidates, preferred_uv, max_preferred_distance_px):
        chosen = self.original_choose(candidates, preferred_uv, max_preferred_distance_px)
        self.selection = {
            "result_index": chosen["instance_index"],
            "native_anchor_index": int(self.arrays["segment_kept_ids"][chosen["instance_index"]]),
            "confidence": float(chosen["confidence"]), "mask_consistent": bool(chosen["mask_consistent"]),
            "bbox_xywh_received_raster": list(chosen["bbox"]), "class": chosen["label"],
            "has_preferred_uv": preferred_uv is not None, "has_preferred_distance": max_preferred_distance_px is not None,
        }
        return chosen

    def finish(self, detection, mask):
        """Collect the complete one-call trace, independent of target geometry."""
        _require(self.nms_trace is not None and self.seg_trace is not None
                 and self.wrapper_trace is not None, "Missing engine, segment or wrapper trace")
        accepted = bool(detection is not None and mask is not None)
        _require(accepted == bool(self.selection and self.selection["mask_consistent"]),
                 "Logged frozen wrapper acceptance differs from detector return")
        if accepted:
            stage = "accepted"
        elif self.nms_trace["finite_positive_area_rows"] == 0:
            stage = "no_finite_positive_area_decode"
        elif self.nms_trace["after_conf"] == 0:
            stage = "confidence_threshold"
        elif self.nms_trace["after_engine_class_filter"] == 0:
            stage = "native_class_filter"
        elif self.nms_trace["after_nms"] == 0:
            stage = "native_nms_no_kept_box"
        elif self.seg_trace["after_nonempty_native_masks"] == 0:
            stage = "segmentation_mask_empty"
        elif self.selection is None:
            stage = "wrapper_class_or_box_rejection"
        else:
            stage = "wrapper_required_mask_unavailable_or_inconsistent"
        return ({"terminal_detector_stage": stage, "accepted": accepted, "native_nms": self.nms_trace,
                 "native_segmentation": self.seg_trace, "wrapper_results": self.wrapper_trace,
                 "wrapper_selection": self.selection, "ground_truth_used": False},
                self.arrays)
