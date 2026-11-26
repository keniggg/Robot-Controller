"""Observe the sealed tracker call frames without changing their data or outputs.

The observer records only handles and copies from the original computations on
a fixed set of audit windows. It does not load reference masks or labels.
"""
from math import isfinite
from pathlib import PurePath
import sys


WINDOWS = ((0, 4), (275, 281), (330, 349), (617, 628),
           (790, 815), (845, 855), (985, 1012))
FUNCTIONS = frozenset(('_flow', '_geometry', '_track'))


def numerical_json(value):
    if isinstance(value, list):
        return [numerical_json(v) for v in value]
    if isinstance(value, float) and not isfinite(value):
        return None
    return value


def list_if_array(value):
    return numerical_json(value.tolist()) if value is not None else None


def size_if_array(value):
    return int(value.sum()) if value is not None else None


def region(mask):
    if mask is None or not mask.any():
        return None
    y, x = mask.nonzero()
    return {'pixels': int(len(x)),
            'centroid_uv': [float(x.mean()), float(y.mean())],
            'bbox_xyxy': [int(x.min()), int(y.min()), int(x.max()), int(y.max())]}


class FlowObserver:
    def __init__(self):
        self.frame_id = None
        self.active = False
        self.previous_profile = None
        self.record = {}

    def start(self, frame_id):
        if self.active:
            raise RuntimeError('FLOW_OBSERVER_NESTED_FRAME')
        self.frame_id = frame_id
        self.record = {}
        if any(a <= frame_id <= b for a, b in WINDOWS):
            self.previous_profile = sys.getprofile()
            self.active = True
            sys.setprofile(self._profile)

    def finish(self):
        if self.active:
            sys.setprofile(self.previous_profile)
            self.previous_profile = None
            self.active = False
        return list(self.record.values())

    def _profile(self, frame, event, result):
        if event != 'return':
            return
        name = frame.f_code.co_name
        if name not in FUNCTIONS or PurePath(frame.f_code.co_filename).name != 'tracking_algorithms.py':
            return
        data = frame.f_locals
        if name == '_track':
            method = data.get('method')
        else:
            method = frame.f_back.f_locals.get('method')
        if method not in ('V1', 'V2'):
            return
        row = self.record.setdefault(method, {'frame_id': self.frame_id, 'method': method})
        if name == '_flow':
            old = data.get('previous')
            old_mask = old.mask if old is not None else None
            warp = data.get('warp')
            row['flow'] = {
                'reference_frame_id': old.frame.frame_id if old is not None else None,
                'result_present': result is not None,
                'reference_region': region(old_mask),
                'warp_region': region(warp),
                'warp_changed_pixels': int((old_mask ^ warp).sum()) if old_mask is not None and warp is not None else None,
                'affine_old_to_new': list_if_array(data.get('affine')),
            }
            array_keys = ('corners', 'following', 'fstatus', 'keep', 'old_uv', 'new_uv',
                          'backward', 'bstatus', 'fb_err', 'comparable', 'keep_fb',
                          'old_xy', 'new_xy', 'inliers', 'hit', 'model_residual')
            for key in array_keys:
                row['flow'][key] = list_if_array(data.get(key))
        elif name == '_geometry':
            row['geometry'] = {
                'result_present': result is not None,
                'reference_frame_id': data['previous'].frame.frame_id,
                'warp_region': region(data.get('warp')),
                'geometry_region': region(data.get('geometry_mask')),
                'geometric_pair_has_data': list_if_array(data.get('has_data')),
                'geometric_pair_projection_error_px': list_if_array(data.get('position_error')),
                'geometric_pair_depth_error_m': list_if_array(data.get('depth_error')) if 'agree' not in data else None,
                'geometric_pair_compatible': list_if_array(data.get('compatible')),
                'dense_projected_good_samples': size_if_array(data.get('agree')),
                'dense_projection_hit_cells': size_if_array(data.get('support_hits')),
                'dense_projection_mask_removed_px': (
                    int((data['warp'] & ~data['geometry_mask']).sum())
                    if 'geometry_mask' in data else None),
            }
        else:
            original = data.get('previous')
            current = data['self'].state[method]
            detector = data['self'].last_detector
            evidence = data['self'].last_evidence[method]
            prediction = result[0] if result is not None else {}
            row['reference'] = {
                'previous_reference_frame_id': original.frame.frame_id if original is not None else None,
                'current_reference_frame_id': current.frame.frame_id if current is not None else None,
                'new_tracking_evidence_frame_id': evidence.frame_id if evidence is not None else None,
                'accepted_anchor_frame_id': detector.frame.frame_id if detector is not None else None,
                'source_time_s': data['f'].source_s,
                'is_direct_detector_reseed': data.get('detector_mask') is not None,
                'tracker_status': prediction.get('visual_quality_status'),
                'tracker_reject_reason': prediction.get('visual_reject_reason'),
                'before_region': region(original.mask) if original is not None else None,
                'after_region': region(current.mask) if current is not None else None,
            }
