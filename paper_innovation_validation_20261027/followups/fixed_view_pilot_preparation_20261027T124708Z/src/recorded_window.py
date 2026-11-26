"""Post-record file-only contract: derive coverage points from the full tape.

A preflight cannot prove coverage of a future interval. This pure check consumes
the admitted owner trace and requires an explicit matching clock epoch.
"""
import copy
from context_adapter import required_times_from_source_events
from context_checks import check_context,finite
def check_recorded_window(contract,context,events):
    issues=[];begun=set();ended=set();open_stages=set();last=None
    source_names={'source_begin','source_stage','source_end','source_complete_pair'}
    selected=[e for e in events if e.get('event') in source_names]
    for e in selected:
        rid=e.get('read_id');kind=e['event'];t=e.get('monotonic_sec')
        if e.get('clock_domain')!=contract.get('monotonic_clock') or e.get('clock_epoch')!=context.get('clock_epoch'):
            issues.append(dict(code='source_context_clock_binding_unknown',status='unknown'))
        if not finite(t) or (last is not None and t<last):issues.append(dict(code='source_time_invalid_or_reordered',status='fail'))
        if finite(t):last=t
        if kind=='source_begin':
            if not rid or rid in begun:issues.append(dict(code='duplicate_source_read',status='fail'))
            if e.get('owner',{}).get('camera_owner_id')!=context.get('owner_id'):issues.append(dict(code='source_context_owner_differs',status='fail'))
            begun.add(rid)
        elif rid not in begun:issues.append(dict(code='event_without_source_begin',status='fail'))
        elif kind=='source_stage':
            key=(rid,e.get('name'))
            if rid in ended:issues.append(dict(code='stage_after_read_end',status='fail'))
            if e.get('action')=='enter':
                if key in open_stages:issues.append(dict(code='overlapping_same_stage',status='fail'))
                open_stages.add(key)
            elif e.get('action') in ('complete','error'):
                if key not in open_stages:issues.append(dict(code='stage_terminal_without_enter',status='fail'))
                open_stages.discard(key)
            else:issues.append(dict(code='unknown_stage_action',status='fail'))
        elif kind=='source_end':
            if rid in ended:issues.append(dict(code='duplicate_source_end',status='fail'))
            ended.add(rid)
        elif kind=='source_complete_pair' and rid not in ended:issues.append(dict(code='pair_before_source_end',status='fail'))
    if begun!=ended or open_stages:issues.append(dict(code='inflight_or_incomplete_phase_trace',status='unknown'))
    c=copy.deepcopy(context)
    try:c['required_times']=required_times_from_source_events(selected,c['window'])
    except (ValueError,KeyError,TypeError) as exc:issues.append(dict(code='source_window_unknown',status='unknown',reason=str(exc)))
    r=check_context(contract,c)
    all_issues=issues+r['issues']
    return dict(status='fail' if any(i['status']=='fail' for i in all_issues) else 'unknown' if all_issues else 'pass',issues=all_issues,required_times=c.get('required_times'),context=r,scope='observed trace/context integrity only; not capture permission, physical stationarity, precise replay or geometric accuracy',unobserved_source_events='unknown_without_independent_owner_counters')
