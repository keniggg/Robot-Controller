"""Validate a live completed hold for one mapped contact geometry path.

The caller retains its original context, episode and final execution checks.
This helper calls the existing completed-reference provider once; it grants no
motion authority and does not replace an unavailable or moving reference.
"""
import json
import math
import numbers

from .following_model import ARM_NAMES, validate_source_bias_model
from .observation_path_guard import ObservationPathError, wire_digest


def _vector(value, names, label):
    try:
        result = tuple(value)
    except TypeError as exc:
        raise ObservationPathError('CONTACT_GEOMETRY_BASELINE_INVALID_'+label) from exc
    if (len(result) != len(names) or any(isinstance(x, bool)
            or not isinstance(x, numbers.Real) or not math.isfinite(x) for x in result)):
        raise ObservationPathError('CONTACT_GEOMETRY_BASELINE_INVALID_'+label)
    return result


def _sample_bytes(sample):
    # The original stationary source is plain JSON data. Preserve every
    # field, including fields not consumed here; reject noncanonical values.
    return json.dumps(sample, ensure_ascii=False, sort_keys=True,
                      separators=(',', ':'), allow_nan=False).encode('utf-8')


def _owner_lease(node, model):
    # The provider's wire branch returns before its physical-domain binding
    # checks. Require the same live epoch/model for either geometry domain.
    if getattr(node, '_control_reference_epoch_ns', None) != model.epoch_ns:
        raise ObservationPathError('CONTACT_GEOMETRY_BASELINE_LIVE_EPOCH_CHANGED')
    lease = getattr(node, '_physical_reference_lease', None)
    if lease is not None:
        active = validate_source_bias_model(getattr(lease, 'model', None))
        if active.digest != model.digest:
            raise ObservationPathError('CONTACT_GEOMETRY_BASELINE_ACTIVE_MODEL_CHANGED')
    return lease


def geometry_baseline(node, context, trajectory, sample, reference_domain):
    """Return an unchanged provider hold in the mapped trajectory's domain.

    The physical path starts at accepted encoder positions and the wire path
    at SDK positions. Neither its first point's derivatives nor a fabricated
    zero-derivative point can substitute for a live completed controller hold.
    Nonmapped contact routes are outside this helper's scope.
    """
    if (reference_domain not in ('physical', 'wire')
            or not isinstance(context, dict) or not isinstance(sample, dict)):
        raise ObservationPathError('CONTACT_GEOMETRY_BASELINE_CONTEXT_INVALID')
    names = tuple(trajectory.joint_trajectory.joint_names)
    if names != ARM_NAMES or not trajectory.joint_trajectory.points:
        raise ObservationPathError('CONTACT_GEOMETRY_BASELINE_JOINTS_INVALID')
    original_wire = wire_digest(trajectory)
    original_sample = _sample_bytes(sample)
    episode = context.get('physical_reference_episode')
    model = validate_source_bias_model(getattr(episode, 'model', None), sample)
    if context.get('epoch') != model.epoch_ns:
        raise ObservationPathError('CONTACT_GEOMETRY_BASELINE_EPOCH_CHANGED')
    original_model = model.digest
    lease = _owner_lease(node, model)
    provider = getattr(node, '_observation_reference_for_domain', None)
    if not callable(provider):
        raise ObservationPathError('CONTACT_GEOMETRY_BASELINE_PROVIDER_UNAVAILABLE')
    # Preserve the original provider's freshness, successful-write/completed
    # command provenance, zero-v/a and domain conversion checks. Never retry.
    hold = provider(names, model, reference_domain)
    vectors = {field: _vector(getattr(hold, field, ()), names, field.upper())
               for field in ('positions', 'velocities', 'accelerations')}
    if any(x != 0. for field in ('velocities', 'accelerations') for x in vectors[field]):
        raise ObservationPathError('controller desired state is not a stationary hold')
    first = _vector(trajectory.joint_trajectory.points[0].positions, names, 'PATH_START')
    expected = _vector(sample['accepted_positions_rad' if reference_domain == 'physical'
                              else 'sdk_positions_rad'], names, 'SOURCE_START')
    if (any(abs(a-b) > 1e-9 for a,b in zip(vectors['positions'], first))
            or any(abs(a-b) > 1e-9 for a,b in zip(vectors['positions'], expected))):
        raise ObservationPathError('CONTACT_GEOMETRY_BASELINE_START_CHANGED')
    if (wire_digest(trajectory) != original_wire or _sample_bytes(sample) != original_sample
            or context.get('physical_reference_episode') is not episode
            or context.get('epoch') != model.epoch_ns
            or getattr(episode, 'model', None) is not model
            or validate_source_bias_model(model, sample).digest != original_model
            or _owner_lease(node, model) is not lease):
        raise ObservationPathError('CONTACT_GEOMETRY_BASELINE_SOURCE_CHANGED')
    return hold
