"""Opt-in RGB crop proposal from this call's measured depth/support only.

The original RGB implementation already accepts a zero-expanded measured
prism as a search proposal. This experiment supplies that geometry from the
CURRENT candidate instead of a previous contact station. A locked plane is
eligible only with the original current-frame support audit; the plane is then
an audited reference, not a new or assumed current measurement. It creates no phase,
arrival, identity, motion or geometry-completion authority. Original component,
support, area, RGB-validity and association checks still run in the delegate.
"""
from dataclasses import replace
from functools import wraps
from pathlib import Path

from .evidence import reference, write_new


def refine(original, *args, **kwargs):
    # Existing source-owned arrival/contact contexts retain their exact path.
    if (kwargs.get('observation_arrival_retry', False)
            or kwargs.get('observation_spatial_reference') is not None
            or kwargs.get('contact_spatial_reference') is not None):
        return original(*args, **kwargs)
    candidate = args[4] if len(args) > 4 else kwargs['candidate']
    if (candidate.metrics.get('support_current_audit_available') is not True
            or candidate.metrics.get('support_source') not in ('current_ring_fit','locked_base_plane')):
        return original(*args, **kwargs)
    # A successful original call and all other failures retain their result.
    # Only an explicit crop-boundary failure may request a measured crop.
    try:
        return original(*args, **kwargs)
    except ValueError as exc:
        if str(exc) != 'rgb_instance_reaches_search_boundary':
            raise
    from alicia_grasp_modes.rgb_instance import freeze_observation_spatial_reference
    measured = freeze_observation_spatial_reference(
        candidate, candidate.metrics['support_plane_base'])
    current = dict(kwargs, contact_spatial_reference=measured)
    result = original(*args, **current)
    return replace(result, metrics=dict(result.metrics,
        simulation_rgb_crop=dict(policy='same_frame_measured_prism',
            reference_source='this original refine call current candidate and audited support',
            support_plane_source=candidate.metrics['support_source'],
            support_current_audit_available=True,
            trigger='original rgb_instance_reaches_search_boundary',
            footprint_expansion_m=0., historical_pixels_counted=0,
            contact_phase_context_created=False, arrival_retry_enabled=False,
            world_truth_used=False, motion_authorized=False)))


def install(module, output):
    output = Path(output); output.mkdir()
    original = module.refine_candidate
    write_new(output/'configuration.json', dict(schema=1,
        policy='same_frame_measured_prism', implementation=reference(__file__),
        experimental=True, default_enabled=False, production_modified=False,
        reference_scope='same current measured candidate; no previous station or simulator truth',
        trigger='original rgb_instance_reaches_search_boundary only',
        original_checks_retained=True, physical_parameters_changed=False,
        contact_phase_context_created=False, motion_authorized=False))
    @wraps(original)
    def wrapped(*args, **kwargs):
        return refine(original, *args, **kwargs)
    wrapped._simulation_rgb_search_policy = 'same_frame_measured_prism'
    module.refine_candidate = wrapped
    def restore():
        module.refine_candidate = original
    return restore
