"""Observe every original tracker transform on a verified baseline replay."""
import argparse
import base64
from pathlib import Path
import sys
from types import ModuleType
import zlib

import cv2
import numpy as np

from replay_contact_baseline import replay
from recover_visual_sources import PARENT


class FixedTransformObserver:
    """Record original affine and V2's pre-intersection RGB-D support only."""
    def start(self, frame_id):
        self.frame_id = frame_id
        self.by_method = {}
        self.previous_profile = sys.getprofile()
        sys.setprofile(self.observe)

    def finish(self):
        sys.setprofile(self.previous_profile)
        return list(self.by_method.values())

    def observe(self, frame, event, result):
        name = frame.f_code.co_name
        if event != 'return' or name not in ('_flow', '_geometry', '_track'):
            return
        if Path(frame.f_code.co_filename).name != 'tracking_algorithms.py':
            return
        fields = frame.f_locals
        method = fields.get('method') if name == '_track' else frame.f_back.f_locals.get('method')
        assert method in ('V1', 'V2'), method
        row = self.by_method.setdefault(method, {'frame_id': self.frame_id, 'method': method})
        if name == '_flow':
            affinity = fields.get('affine')
            row['flow'] = dict(
                transform_from_frame_id=fields['previous'].frame.frame_id,
                transform_to_frame_id=fields['current'].frame_id,
                transform_matrix=affinity.tolist() if affinity is not None and np.isfinite(affinity).all() else None,
                transform_dtype=str(affinity.dtype) if affinity is not None else None,
                transform_type='forward_partial_affine_similarity_2x3_source_to_destination',
                optical_flow_valid=result is not None,
            )
        elif name == '_geometry':
            hits, kernel = fields.get('support_hits'), fields.get('kernel')
            row['v2_geometry'] = dict(valid=result is not None, frozen_support=None)
            if hits is not None and kernel is not None:
                support = cv2.dilate(hits, kernel).astype(bool) & fields['current'].valid_depth
                packed = np.packbits(support.ravel(order='C'), bitorder='little')
                row['v2_geometry']['frozen_support'] = dict(
                    height_width=list(support.shape), pixels=int(support.sum()),
                    encoding='row_major_packed_little_bits_zlib_base64',
                    data=base64.b64encode(zlib.compress(packed.tobytes())).decode('ascii'),
                )
        else:
            tracker = fields['self']
            before, after, detector = fields['previous'], tracker.state[method], tracker.last_detector
            row.update(
                reference_frame_id=before.frame.frame_id if before else None,
                next_reference_frame_id=after.frame.frame_id if after else None,
                detector_anchor_frame_id=detector.frame.frame_id if detector else None,
                detector_anchor_exposure_s=detector.frame.source_s if detector else None,
                detector_anchor_delivery_s=detector.frame.delivery_s if detector else None,
                detector_anchor_source_step=detector.frame.source_step if detector else None,
                detector_anchor_delivery_step=detector.frame.delivery_step if detector else None,
                original_tracker_status=result[0]['visual_quality_status'],
                original_tracker_reason=result[0]['visual_reject_reason'],
                new_detector_anchor=fields['detector_mask'] is not None,
            )
        if self.previous_profile is not None:
            self.previous_profile(frame, event, result)


def main(args):
    root = args.root.resolve(strict=True)
    out = root / 'results/fixed_trace_original'
    flow_hooks = ModuleType('flow_observer')
    flow_hooks.FlowObserver = FixedTransformObserver
    # Only the observer is substituted. The original consumer/tracker and its
    # archive hash comparisons execute unedited and certify the logging effect.
    if 'flow_observer' in sys.modules:
        raise RuntimeError('Original observer already loaded')
    sys.modules['flow_observer'] = flow_hooks
    replay(root, out, (args.parent or root.parent/PARENT).resolve(strict=True), observed=True)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--root', required=True, type=Path)
    parser.add_argument('--parent', type=Path)
    main(parser.parse_args())
