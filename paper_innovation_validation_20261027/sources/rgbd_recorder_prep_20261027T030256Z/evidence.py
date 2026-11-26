"""Caller-supplied, same-read diagnostic evidence; no SDK access or reset."""
from frames import bind_evidence, clone


def owner_evidence(metadata, source_kind, owner_id=None, epoch=None, configuration=None,
                   reset_reason=None, initial_history_state=None,
                   advanced_json_text=None, advanced_readback_monotonic_sec=None):
    """Wrap only fields actually observed by a future owner-thread hook.

    Missing values remain None. This function never calls an owner method,
    touches a filter, reads temperature, changes qualification or sets a preset.
    Actual producer integration is a separate, unperformed step.
    """
    record = dict(schema='rgbd_owner_evidence_v1', source_kind=source_kind,
        capture_id=metadata['capture_id'], source_stamp_ns=metadata['source_stamp_ns'],
        geometry_activation_stamp_ns=metadata['geometry_activation_stamp_ns'],
        device_frame_numbers={k: v['frame_number'] for k, v in metadata['device_frames'].items()},
        owner_id=owner_id, epoch=epoch, configuration=configuration, reset_reason=reset_reason,
        initial_history_state=initial_history_state, advanced_json_text=advanced_json_text,
        advanced_readback_monotonic_sec=advanced_readback_monotonic_sec)
    bind_evidence(metadata, record, source_kind)
    return clone(record)
