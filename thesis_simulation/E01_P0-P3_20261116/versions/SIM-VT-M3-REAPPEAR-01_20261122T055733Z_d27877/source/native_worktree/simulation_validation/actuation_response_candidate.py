"""Isolated, explicit candidate for re-probing already confirmed actuation.

This creates a derived header for finite experiments. Production stays read
only. It changes no initial-enable test, active probe deadline, threshold or
feedback freshness rule. The original header is reconstructed byte for byte
by reversing the three declared replacements.
"""
from pathlib import Path
from .evidence import reference, write_new


OLD = '''            non_trivial = non_trivial || (stream_axis_started_[i] &&
                std::abs(target[i] - stream_command_baseline_[i]) >=
                    config_.command_probe_min_delta_rad);'''

NEW = '''            const double command_delta = target[i] - stream_command_baseline_[i];
            const double remaining = target[i] - latest_feedback_[i];
            const bool needs_new_response = state_ != ActuationState::CONFIRMED ||
                (command_delta * remaining > 0.0 &&
                 std::abs(remaining) >= config_.command_probe_min_delta_rad);
            non_trivial = non_trivial || (stream_axis_started_[i] &&
                std::abs(command_delta) >= config_.command_probe_min_delta_rad &&
                needs_new_response);'''

ADD_AXIS_OLD = '''                if (stream_axis_started_[i] &&
                    std::abs(delta) >= config_.command_probe_min_delta_rad) {'''

ADD_AXIS_NEW = '''                const double remaining_demand = target[i] - latest_feedback_[i];
                const bool needs_new_axis_response = state_ != ActuationState::CONFIRMED ||
                    (delta * remaining_demand > 0.0 &&
                     std::abs(remaining_demand) >= config_.command_probe_min_delta_rad);
                if (stream_axis_started_[i] &&
                    std::abs(delta) >= config_.command_probe_min_delta_rad &&
                    needs_new_axis_response) {'''

INITIAL_AXIS_OLD = '''            probe_requested_delta_[i] = stream_axis_started_[i]
                ? target[i] - stream_command_baseline_[i] : 0.0;'''

INITIAL_AXIS_NEW = '''            const double delta = target[i] - stream_command_baseline_[i];
            const double remaining_demand = target[i] - latest_feedback_[i];
            const bool needs_axis_response = state_ != ActuationState::CONFIRMED ||
                (delta * remaining_demand > 0.0 &&
                 std::abs(remaining_demand) >= config_.command_probe_min_delta_rad);
            probe_requested_delta_[i] = stream_axis_started_[i] && needs_axis_response
                ? delta : 0.0;'''

REPLACEMENTS = ((OLD, NEW), (ADD_AXIS_OLD, ADD_AXIS_NEW),
                (INITIAL_AXIS_OLD, INITIAL_AXIS_NEW))


def validate_scope(enabled, *, qualified_phase, virtual_execution, task_clock):
    if type(enabled) is not bool or (enabled and not (
            qualified_phase and virtual_execution and task_clock == 'physics')):
        raise ValueError('actuation response candidate requires qualified isolated physical-time execution')


def derive(original, output):
    original, output = Path(original), Path(output)
    raw = original.read_bytes()
    modified = raw
    for before, after in REPLACEMENTS:
        if modified.count(before.encode()) != 1:
            raise ValueError('original actuation probe source differs')
        modified = modified.replace(before.encode(), after.encode())
    restored = modified
    for before, after in reversed(REPLACEMENTS):
        restored = restored.replace(after.encode(), before.encode())
    if restored != raw:
        raise ValueError('undeclared candidate source change')
    output.mkdir()
    target = output/'actuation_confirmation.hpp'
    target.write_bytes(modified)
    write_new(output/'derivation.json', dict(original=reference(original),
        candidate=reference(target), replacement_scope='consistent new probe/axis admission while already CONFIRMED',
        declared_replacements=len(REPLACEMENTS),
        initial_probe_and_active_deadline_changed=False, thresholds_changed=False,
        feedback_or_commands_changed=False, production_modified=False))
    return target
