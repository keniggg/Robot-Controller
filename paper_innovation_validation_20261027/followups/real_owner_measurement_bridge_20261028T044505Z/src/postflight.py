"""Offline postflight, after the bounded measurement has terminated.
Storage, finite measurement and full context acceptance are separate results.
"""
from pathlib import Path
import json
from bridge_contract import canonical,sha,path_without_alias
from recorded_window import check_recorded_window
from measurements import summarize

def inspect_recording(root,context_contract=None,context_bindings=None):
    root=path_without_alias(root);issues=[];events=[];control={};payload={}
    def fail(x):issues.append(x)
    try:control=json.loads((root/'control/CONTROL_RESULT.json').read_text())
    except (OSError,ValueError):fail('coordinator_terminal_receipt_missing')
    if control.get('state')!='MEASUREMENT_CLOSED' or control.get('failures'):fail('measurement_fault_timeout_or_not_closed')
    if control.get('inflight_read') is not None or control.get('owner_operation') is not None:fail('owner_inflight')
    w=control.get('writer',{})
    if not (w.get('transport_stopped') and w.get('child_returncode')==0 and not w.get('pending_events') and not w.get('writer_errors') and not w.get('observer_dropped') and not w.get('writer_event_errors')):fail('writer_not_cleanly_drained')
    if not w.get('observer_conserved') or not w.get('writer_conserved'):fail('writer_counter_conservation')
    if control.get('terminal_monotonic') is not None and control.get('drain_deadline') is not None and control['terminal_monotonic']>=control['drain_deadline']:fail('late_coordinator_completion')
    try:
        payload=json.loads((root/'payload/PAYLOAD_CLOSED.json').read_text());raw=(root/'payload/manifest.json').read_bytes()
        if sha(raw)!=payload['manifest_sha256']:raise ValueError('manifest hash differs')
        for name,row in json.loads(raw)['files'].items():
            p=path_without_alias(root/'payload'/name)
            if (root/'payload') not in p.parents:raise ValueError('manifest path escape')
            b=p.read_bytes()
            if len(b)!=row['bytes'] or sha(b)!=row['sha256']:raise ValueError('payload hash differs: '+name)
        events=[json.loads(s) for s in (root/'payload/events.jsonl').read_text().splitlines()]
        if payload.get('event_errors') or payload.get('events_written')!=w.get('writer_events_written'):fail('payload_ack_counts_differ')
    except (OSError,ValueError,KeyError,TypeError) as exc:fail('payload_missing_or_unverified:'+str(exc))
    starts=[e for e in events if e.get('event')=='source_begin'];ends=[e for e in events if e.get('event')=='source_end'];pairs=[e for e in events if e.get('event')=='source_complete_pair']
    sources=control.get('source',{})
    if not starts or len(starts)!=len(ends) or len(starts)!=sources.get('source_started'):fail('source_attempt_count_or_end_missing')
    start_ids=[e.get('read_id') for e in starts];end_ids=[e.get('read_id') for e in ends];pair_ids=[e.get('read_id') for e in pairs]
    if len(set(start_ids))!=len(start_ids) or len(set(end_ids))!=len(end_ids) or set(start_ids)!=set(end_ids):fail('source_read_identity_conservation')
    if sources.get('source_started')!=sum(sources.get(k,0) for k in ('source_complete','source_rejected','source_errors')):fail('source_counter_conservation')
    if len(set(pair_ids))!=len(pair_ids):fail('duplicate_same_read_pair')
    if len(pairs)!=sources.get('source_complete') or len(pairs)!=payload.get('frames_written'):fail('same_read_frame_count_differs')
    if sources.get('source_errors') or sources.get('source_rejected'):fail('source_rejected_or_error')
    terminals=control.get('publication_terminals',{})
    if set(terminals)!=set(pair_ids) or any(v!='publish_complete' for v in terminals.values()):fail('publication_terminal_missing_or_loss')
    if sources.get('publication_attempts')!=len(pairs) or sources.get('publication_completed')!=len(pairs):fail('publication_attempt_count_differs')
    if control.get('cutoff_reason') not in ('source_budget','duration_limit'):fail('planned_admission_budget_not_completed')
    if any(e.get('source_kind')!=control.get('source_kind') for e in events):fail('provenance_mismatch')
    if context_contract is None or context_bindings is None:
        context=dict(status='unknown',issues=[dict(code='explicit_source_bound_context_contract_not_supplied',status='unknown')])
    else:
        from context_from_tape import derive
        try:
            context_evidence,decode_errors=derive(root,context_contract,context_bindings,control)
            context=check_recorded_window(context_contract,context_evidence,events)
            if decode_errors:
                context['status']='unknown' if context['status']=='pass' else context['status']
                context['decode_errors']=decode_errors
        except (OSError,ValueError,KeyError,TypeError) as exc:context=dict(status='unknown',issues=[dict(code='context_binding_or_source_missing',reason=str(exc))])
    measurement_ok=not issues
    all_ok=measurement_ok and context.get('status')=='pass'
    layer=dict(source={k:v for k,v in sources.items() if k.startswith(('source_','filter_','errors_'))},publication={k:v for k,v in sources.items() if k.startswith('publication_')},observer={k:v for k,v in w.items() if k.startswith('observer_')},writer=w,context=control.get('context_counts'))
    return dict(schema='research_measurement_postflight_v1',source_kind=control.get('source_kind','unknown'),finite_measurement_integrity='pass' if measurement_ok else 'fail',issues=issues,context_window=context,
        full_window_recording_accepted=all_ok,physical_or_innovation_validated=False,metrics=summarize(events,layer,control.get('source_kind','unknown')),
        thresholds_missing_do_not_retroactively_cancel_measurement=True,control_sha256=sha((root/'control/CONTROL_RESULT.json').read_bytes()) if control else None,
        payload_manifest_sha256=payload.get('manifest_sha256'))

def write_postflight(root,report_dir,context_contract=None,context_bindings=None):
    """Exclusive new report directory; never edit raw evidence or prior results."""
    result=inspect_recording(root,context_contract,context_bindings)
    p=path_without_alias(report_dir);p.mkdir()
    (p/'POSTFLIGHT.json').write_bytes(canonical(result))
    if result['full_window_recording_accepted']:
        (p/'RECORDING_INTEGRITY_SEAL.json').write_bytes(canonical(dict(postflight_sha256=sha((p/'POSTFLIGHT.json').read_bytes()),source_kind=result['source_kind'],physical_or_innovation_validated=False)))
    return result
