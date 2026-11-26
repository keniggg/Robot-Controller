"""Validate an initial exploration budget before any task gateway operation."""
from collections.abc import Mapping

from .bilateral_unresolved_observation import (
    FIELD, POLICY, BINDING_KEYS, validate_unresolved_first_side_evidence)


def validate_unresolved_first_side_plan(metadata, grasp_config, *, report=None, active_session=None):
    trigger = metadata.get('trigger_evidence', {})
    gaps = metadata.get('measured_missing_sides', ())
    source_gaps = trigger.get('measured_missing_sides', ()) if isinstance(trigger, Mapping) else ()
    def marked(rows):
        return isinstance(rows, (list, tuple)) and any(
            isinstance(row, Mapping) and FIELD in row for row in rows)
    if not (marked(gaps) or marked(source_gaps)):
        return  # Existing ordinary/precision/one-view policies are unchanged.
    if (metadata.get('phase') != 'observation_prefix'
            or metadata.get('diagnostic_observation_only') is not False
            or active_session is not None
            or any(k in metadata for k in ('session_id', 'view_index', 'previous_view_index'))
            or gaps != source_gaps or not isinstance(trigger, dict)
            or trigger.get('contact_or_motion_authorized') is not False
            or metadata.get('target_epoch') != trigger.get('target_epoch')
            or metadata.get('target_track_id') != trigger.get('target_track_id')):
        raise ValueError('FIRST_SIDE_EXPLORATION_PLAN_SOURCE_MISMATCH')
    binding = {name: trigger.get(name) for name in BINDING_KEYS}
    version = grasp_config.get('unknown_observe_return_session_version')
    limit = grasp_config.get('unknown_observe_return_max_observations')
    if (type(version) is not int or version != 2 or type(limit) is not int
            or not 2 <= limit <= 3):
        raise ValueError('FIRST_SIDE_EXPLORATION_BUDGET_UNAVAILABLE')
    budget = dict(session_version=version, max_observations=limit,
        completed_observations=0, remaining_observations=limit)
    try:
        gain = report['selected']['observation_view']['observe_return_missing_side_gain']
        noise = gain['depth_uncertainty_m']
        if gain['ok'] is not True:
            raise ValueError('selected view has no validated information gain')
    except (KeyError, TypeError) as exc:
        raise ValueError('FIRST_SIDE_EXPLORATION_SELECTED_GAIN_MISSING') from exc
    proofs = []
    for gap in gaps:
        if FIELD in gap:
            proofs.append(validate_unresolved_first_side_evidence(gap,
                expected_source_binding=binding, expected_budget=budget,
                expected_depth_uncertainty_m=noise))
    if gain.get('observation_span_policy') == POLICY and not any(
            gain.get('exploration_evidence_sha256') == proof['evidence_sha256']
            and gain.get('exploration_source_binding') == binding for proof in proofs):
        raise ValueError('FIRST_SIDE_EXPLORATION_SELECTED_SOURCE_MISMATCH')
