"""Explicit simulation-only target-intent proposal beyond the center reticle.

The original selector remains the default. This opt-in policy implements the
user's single unknown object anywhere inside the image requirement. Only an
initial no_center_instance with exactly one original measured candidate can
use it. Locked identity/loss/ambiguity behavior is the original implementation.
No depth, image, candidate geometry, timestamp, quality or motion check changes.
"""
import inspect
import json
from pathlib import Path

import numpy as np

from .evidence import reference, write_new

POLICIES = ('original', 'unique_interior')
BORDER_FRACTION = .10  # Same frozen interior reserve as centered_scene_catalog.


def tracker_class(original, emit=lambda row: None):
    class UniqueInteriorTracker(original):
        def choose(self, result, shape):
            chosen, reason = super().choose(result, shape)
            if chosen is not None or reason != 'no_center_instance' or self.anchor is not None or self.lost:
                return chosen, reason
            row = dict(policy='unique_interior', original_reason=reason,
                       measured_candidate_count=len(result.candidates), image_shape=list(shape),
                       initial_proposal_only=True, motion_authorized=False)
            if len(result.candidates) != 1:
                reason = 'ambiguous_interior_instances' if result.candidates else reason
            else:
                candidate = result.candidates[0]
                x, y, width, height = candidate.bbox
                image_height, image_width = shape[:2]
                mask = np.asarray(candidate.mask)
                reserve = np.array([image_width, image_height])*BORDER_FRACTION
                valid_box = (np.isfinite([x,y,width,height]).all() and width>0 and height>0
                    and x>=reserve[0] and y>=reserve[1]
                    and x+width<=image_width-reserve[0] and y+height<=image_height-reserve[1])
                # Check the measured mask too; a misleading box cannot hide
                # truncation or another disconnected boundary-touching patch.
                yy, xx = np.nonzero(mask) if mask.shape == tuple(shape[:2]) else ([], [])
                valid_mask = (len(xx)>0 and min(xx)>=reserve[0] and min(yy)>=reserve[1]
                    and max(xx)<image_width-reserve[0] and max(yy)<image_height-reserve[1])
                row.update(bbox=list(candidate.bbox), center_uv=candidate.center_uv.tolist(),
                           quality=float(candidate.quality), border_fraction=BORDER_FRACTION)
                if not valid_box or not valid_mask:
                    reason = 'initial_instance_outside_image_reserve'
                else:
                    # This is a proposal. UnknownTabletopPerception still
                    # executes its original quality/refinement/InitialAcquisition
                    # checks before committing the real generation target.
                    self.anchor = self.last = candidate
                    self.plane_base = result.plane_base.copy()
                    chosen, reason = candidate, 'acquired'
            emit(dict(row, proposal_selected=chosen is not None, reason=reason))
            return chosen, reason
    return UniqueInteriorTracker


def install(module, output, clock):
    output = Path(output)
    output.mkdir()
    stream = (output/'events.jsonl').open('x', buffering=1)
    original = module.TargetTracker
    write_new(output/'configuration.json', dict(schema=1, policy='unique_interior',
        original_tracker=reference(inspect.getfile(original)), variant=reference(__file__),
        source_default_unchanged=True, physical_parameters_changed=False,
        image_edge_reserve_fraction=BORDER_FRACTION, multiple_candidates_rejected=True,
        locked_identity_implementation='unchanged original TargetTracker.choose',
        original_multiframe_quality_support_timing_and_motion_checks_retained=True,
        scope='initial target intent policy only; not grasp authority', world_truth_used=False))
    def emit(row):
        stream.write(json.dumps(dict(row, observed_at_source_clock_ns=clock()), allow_nan=False)+'\n')
    module.TargetTracker = tracker_class(original, emit)
    return stream
