"""Source-bound first-side exploration, never measured contact evidence.

This isolated candidate distinguishes two unresolved side heights from an
already measured opposing face. It preserves every original point count,
height and bound. Real registration and contact gates remain necessary.
"""
from copy import deepcopy
import hashlib
import json
import math
from numbers import Real


FIELD = 'bilateral_unresolved_first_side_evidence'
POLICY = 'bilateral_unresolved_first_side_exploration_v1'
BINDING_KEYS = ('request_id', 'generation', 'target_epoch', 'target_track_id',
                'snapshot_stamp_ns')


def _digest(value):
    return hashlib.sha256(json.dumps(value, sort_keys=True, separators=(',', ':'),
        allow_nan=False).encode()).hexdigest()


def _number(value, name, *, positive=False):
    if (isinstance(value, bool) or not isinstance(value, Real)
            or not math.isfinite(value) or value < 0. or (positive and value <= 0.)):
        raise ValueError('invalid ' + name)
    return float(value)


def _binding(value):
    if not isinstance(value, dict) or set(value) != set(BINDING_KEYS):
        raise ValueError('first-side exploration requires exact source binding')
    result = deepcopy(value)
    for key in ('request_id', 'generation', 'target_epoch', 'snapshot_stamp_ns'):
        if type(result[key]) is not int or result[key] < (1 if key in
                ('request_id', 'snapshot_stamp_ns') else 0):
            raise ValueError('invalid source ' + key)
    if not isinstance(result['target_track_id'], str) or not result['target_track_id'].strip():
        raise ValueError('invalid source target_track_id')
    return result


def _budget(session_version, max_observations, completed_observations):
    if (type(session_version) is not int or session_version != 2
            or type(max_observations) is not int or not 1 <= max_observations <= 3
            or type(completed_observations) is not int
            or not 0 <= completed_observations <= max_observations):
        raise ValueError('invalid first-side exploration observation budget')
    return dict(session_version=session_version, max_observations=max_observations,
        completed_observations=completed_observations,
        remaining_observations=max_observations-completed_observations)


def _source_measurements(gap, binding):
    """Validate both original measurement directions, without a new gate."""
    from .observe_return_visual import missing_side_observation_span
    if not isinstance(gap, dict):
        raise ValueError('first-side exploration requires a measured gap')
    raw = deepcopy(gap)
    raw.pop(FIELD, None)
    if (raw.get('failure_code') != 'BILATERAL_SURFACE_EVIDENCE_MISSING'
            or raw.get('contact_or_motion_authorized') is not False
            or raw.get('side_measurement_basis') != 'before_common_support_intersection'
            or raw.get('missing_side_policy') != 'insufficient_samples_or_weakest_independent_height'
            or raw.get('support_height_reference') != 'target_center_along_support_normal'
            or raw.get('target_epoch') != binding['target_epoch']
            or type(raw.get('target_epoch')) is not int
            or raw.get('target_track_id') != binding['target_track_id']):
        raise ValueError('first-side exploration measurement identity or basis differs')
    stamps = raw.get('source_view_stamps_ns')
    if (not isinstance(stamps, (list, tuple)) or not stamps
            or any(type(v) is not int or not 0 < v <= binding['snapshot_stamp_ns'] for v in stamps)
            or any(a >= b for a, b in zip(stamps, stamps[1:]))
            or binding['snapshot_stamp_ns'] != stamps[-1]):
        raise ValueError('first-side exploration source stamps differ')
    signs = raw.get('missing_side_signs')
    if (not isinstance(signs, (tuple, list)) or not signs
            or any(type(v) is not int or v not in (-1, 1) for v in signs)
            or len(set(signs)) != len(signs)):
        raise ValueError('invalid measured missing side signs')
    if 'measured_common_height_m' not in raw:
        raise ValueError('measured common-height result missing')
    common = raw['measured_common_height_m']
    if common is not None:
        _number(common, 'measured common height')
    _number(raw.get('object_height_m'), 'object height', positive=True)
    # The original helper validates the count/span contract and each opposite
    # bound separately. Removing only our own marker prevents recursion.
    for sign in (-1, 1):
        missing_side_observation_span(raw, sign)
    for side in ('negative', 'positive'):
        bounds = raw.get(side+'_support_height_bounds_m')
        if bounds is None:
            raise ValueError('independent side-height bounds missing')
    return raw


def _eligible(raw, noise, budget):
    # Do not replace any positive existing common band, even one smaller than
    # the observation noise. Original contact/precision paths retain it.
    if (raw['measured_common_height_m'] is not None
            and raw['measured_common_height_m'] > 0.):
        return False
    if budget['completed_observations'] != 0 or budget['remaining_observations'] < 1:
        return False
    minimum = raw['minimum_points_per_side']
    for side in ('negative', 'positive'):
        count = raw[side+'_measured_points']
        span = raw[side+'_measured_height_m']
        # Already supported zero/insufficient-count exploration stays original.
        if count < minimum or not 1e-9 < span <= noise:
            return False
    return raw['object_height_m'] > noise


def bind_unresolved_first_side_exploration(gaps, *, depth_uncertainty_m,
        source_binding, session_version, max_observations, completed_observations):
    """Return copied gaps with a narrowly typed proposal, or original copies.

    Invalid source/budget/measurement evidence raises ValueError. A valid but
    inapplicable source keeps the original capped policy, without a fallback.
    This candidate permits only the initial view (completed_observations=0).
    """
    noise = _number(depth_uncertainty_m, 'source visual uncertainty', positive=True)
    binding = _binding(source_binding)
    budget = _budget(session_version, max_observations, completed_observations)
    if not isinstance(gaps, (tuple, list)) or not gaps:
        raise ValueError('measured missing-side gaps missing')
    result = []
    for gap in gaps:
        if not isinstance(gap, dict):
            raise ValueError('first-side exploration requires a measured gap')
        if FIELD in gap:
            validate_unresolved_first_side_evidence(gap,
                expected_source_binding=binding, expected_budget=budget,
                expected_depth_uncertainty_m=noise)
        raw = _source_measurements(gap, binding)
        if _eligible(raw, noise, budget):
            proof = dict(policy=POLICY, source_binding=deepcopy(binding),
                depth_uncertainty_m=noise, observation_budget=deepcopy(budget),
                required_remaining_observations=1, original_gap_sha256=_digest(raw),
                prediction_only=True, measured_registration_required=True,
                common_contact_band_predicted=False, contact_or_motion_authorized=False,
                reason='both_measured_side_height_spans_unresolved_at_source_resolution')
            proof['evidence_sha256'] = _digest(proof)
            raw[FIELD] = proof
        result.append(raw)
    return tuple(result)


def validate_unresolved_first_side_evidence(gap, *, expected_source_binding=None,
        expected_budget=None, expected_depth_uncertainty_m=None):
    """Validate the type and every binding before interpreting its prediction."""
    if not isinstance(gap, dict) or not isinstance(gap.get(FIELD), dict):
        raise ValueError('first-side exploration evidence missing')
    proof = deepcopy(gap[FIELD])
    expected_fields = {'policy', 'source_binding', 'depth_uncertainty_m',
        'observation_budget', 'required_remaining_observations', 'original_gap_sha256',
        'prediction_only', 'measured_registration_required', 'common_contact_band_predicted',
        'contact_or_motion_authorized', 'reason', 'evidence_sha256'}
    if set(proof) != expected_fields:
        raise ValueError('first-side exploration evidence fields differ')
    checksum = proof.pop('evidence_sha256')
    if checksum != _digest(proof):
        raise ValueError('first-side exploration evidence digest differs')
    if (proof['policy'] != POLICY or proof['prediction_only'] is not True
            or proof['measured_registration_required'] is not True
            or proof['common_contact_band_predicted'] is not False
            or proof['contact_or_motion_authorized'] is not False
            or type(proof['required_remaining_observations']) is not int
            or proof['required_remaining_observations'] != 1
            or proof['reason'] != 'both_measured_side_height_spans_unresolved_at_source_resolution'):
        raise ValueError('first-side exploration claim differs')
    binding = _binding(proof['source_binding'])
    noise = _number(proof['depth_uncertainty_m'], 'source visual uncertainty', positive=True)
    b = proof['observation_budget']
    if not isinstance(b, dict) or set(b) != {'session_version', 'max_observations',
            'completed_observations', 'remaining_observations'}:
        raise ValueError('first-side exploration budget fields differ')
    budget = _budget(b['session_version'], b['max_observations'], b['completed_observations'])
    if b != budget or type(b['remaining_observations']) is not int:
        raise ValueError('first-side exploration remaining budget differs')
    if expected_source_binding is not None and binding != _binding(expected_source_binding):
        raise ValueError('first-side exploration source binding changed')
    if expected_budget is not None and budget != expected_budget:
        raise ValueError('first-side exploration configured budget changed')
    if (expected_depth_uncertainty_m is not None
            and noise != _number(expected_depth_uncertainty_m, 'source visual uncertainty', positive=True)):
        raise ValueError('first-side exploration source resolution changed')
    raw = _source_measurements(gap, binding)
    if proof['original_gap_sha256'] != _digest(raw) or not _eligible(raw, noise, budget):
        raise ValueError('first-side exploration measurements or eligibility changed')
    proof['evidence_sha256'] = checksum
    return proof


def unresolved_first_side_span(gap, sign):
    """Return exploration extent only after original measured checks pass."""
    proof = validate_unresolved_first_side_evidence(gap)
    if type(sign) is not int or sign not in gap['missing_side_signs']:
        raise ValueError('first-side exploration requested an unbound side')
    height = float(gap['object_height_m'])
    return height, dict(observation_span_policy=POLICY, observation_span_m=height,
        exploration_source_binding=deepcopy(proof['source_binding']),
        exploration_evidence_sha256=proof['evidence_sha256'],
        exploration_depth_uncertainty_m=proof['depth_uncertainty_m'],
        exploration_observation_budget=deepcopy(proof['observation_budget']),
        opposite_measured_points=gap[('positive' if sign == -1 else 'negative')+'_measured_points'],
        opposite_measured_span_m=gap[('positive' if sign == -1 else 'negative')+'_measured_height_m'],
        retained_opposite_height_resolved=False, exploration_prediction_only=True,
        common_contact_band_predicted=False, measured_registration_required=True,
        contact_or_motion_authorized=False)
