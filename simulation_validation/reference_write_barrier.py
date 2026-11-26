"""Explicit simulation candidate: freeze optional writes at a paired gate.

Production's retained SDK keepalives are not currently suppressed by these
gates. This candidate changes that scheduling, not their original release
predicates. An already committed write may drain through its real subscriber;
no observer timestamp, cache field or acknowledgement is manufactured here.
"""
import numpy as np


def validate_scope(enabled, *, qualified_phase, virtual_execution, task_clock):
    if type(enabled) is not bool or (enabled and not (
            qualified_phase and virtual_execution and task_clock == 'physics')):
        raise ValueError('reference write barrier requires qualified isolated physical-time execution')


def optional_commit_barrier(execution, target, velocity):
    """Return proof metadata only for the current original paired gate.

    Mixed RPC transition phases, manual/fault states and unrelated bindings do
    not acquire this candidate's authority; their original transport behavior
    remains responsible for admission/rejection. Once a matching gate is
    established, an unwritten or moving/changing command is rejected rather
    than hidden by suppression.
    """
    from alicia_flexible_grasp.robot.physical_reference_client import PhysicalReferenceLease
    states = execution.reference.snapshot_states()
    phases = (PhysicalReferenceLease.PREPARED, PhysicalReferenceLease.RELEASE_PENDING)
    if (len(states) != 2 or states[0].phase not in phases
            or states[1].phase != states[0].phase
            or any(not s.output_gated for s in states) or execution.manual):
        return None
    gateway = getattr(getattr(execution, 'speed_profiles', None), 'gateway', None)
    lease = getattr(gateway, '_physical_reference_lease', None)
    if type(lease) is not PhysicalReferenceLease:
        return None
    if getattr(gateway, '_control_reference_epoch_ns', None) != lease.model.epoch_ns:
        return None
    for state in states:
        for field in ('binding_id', 'owner_token', 'epoch_ns', 'selection_generation',
                      'plan_sha256', 'model_sha256', 'deadline_ns', 'episode_id',
                      'episode_deadline_ns', 'previous_binding_id'):
            if getattr(state, field) != getattr(lease.template, field):
                return None
        if tuple(state.bias_rad) != tuple(lease.model.bias_rad):
            return None
    lease.check_deadline()
    now = execution.bus.now_ns
    if any(not s.evidence_valid or not 0 <= now-s.header.stamp.to_nsec() <= 500000000
           for s in states):
        raise ValueError('reference write barrier original gate evidence is stale or invalid')
    driver = execution.driver
    if (not driver.acquired or execution.write_stamp <= 0 or execution.last_transmit < 0
            or getattr(driver, 'last_committed_stamp', None) != execution.write_stamp
            or getattr(driver, 'last_command_step', 0) <= 0
            or getattr(driver, 'last_command_step', 0) > execution.write_step
            or not 0 <= now-execution.write_stamp <= 500000000):
        raise ValueError('reference write barrier requires a prior successful actual SDK commit')
    written = np.asarray(execution.written, dtype=float)
    target = np.asarray(target, dtype=float)
    velocity = np.asarray(velocity, dtype=float)
    if (any(v.shape != (8,) or not np.isfinite(v).all()
            for v in (written, target, velocity)) or np.any(velocity != 0.)):
        raise ValueError('reference write barrier requires a finite stationary physical command')
    canonical, words = driver.quantize_command(written)
    proposed, proposed_words = driver.quantize_command(target)
    if (np.asarray(words).shape != (7,) or np.asarray(proposed_words).shape != (7,)
            or not np.array_equal(canonical, written)
            or not np.array_equal(target, written)
            or not np.array_equal(proposed, written)
            or not np.array_equal(proposed_words, words)):
        raise ValueError('reference write barrier cannot suppress an arm or gripper command change')
    expected = (lease.template.baseline_sdk_counts if states[0].phase == lease.PREPARED
                else lease.release_counts)
    if (expected is None or tuple(expected) != tuple(int(x) for x in words[:6])
            or any(tuple(s.sdk_counts) != tuple(expected) for s in states)):
        raise ValueError('reference write barrier retained SDK words do not match the paired gate')
    # pending_complete can be false while a pre-gate actual same-word commit
    # is still arriving on its original subscription. Leave it false; the
    # unchanged release later requires true pending/stationary evidence.
    return dict(binding_id=lease.model.binding_id, phase=int(states[0].phase),
                retained_write_stamp_ns=execution.write_stamp,
                sdk_position_words=[int(x) for x in words],
                observed_sdk_stamps_ns=[int(s.sdk_stamp_ns) for s in states],
                observed_pending_complete=[bool(s.pending_complete) for s in states],
                physical_command_unchanged=True, source_cache_modified=False,
                candidate_changes_production_scheduling=True)
