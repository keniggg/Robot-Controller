"""Decode already supplied callback bytes; never subscribe or query a source.

Bindings are required observations/contracts, not inferred from frame names.
The caller retains the original event once; TF edges are derived views of it.
"""
import hashlib
from wire_content import decode
def rows_from_callback(kind,raw,definition,event,binding,contract):
    if kind not in ('tf','tf_static','sdk_command','accepted_feedback'):raise ValueError('unknown context stream')
    for k in ('camera_owner_id','control_owner_id','clock_epoch','clock_domain'):
        if not binding.get(k):raise ValueError('binding unknown: '+k)
    for k in ('message_type','md5','publisher','received_monotonic','sequence'):
        if event.get(k) is None:raise ValueError('callback provenance unknown: '+k)
    decoded=decode(raw,event['message_type'])
    base=dict(owner_id=binding['camera_owner_id'],control_owner_id=binding['control_owner_id'],clock_epoch=binding['clock_epoch'],clock_domain=binding['clock_domain'],publisher=event['publisher'],arrival_monotonic=event['received_monotonic'],observer_seq=event['sequence'],message_type=event['message_type'],md5=event['md5'],message_definition=definition,message_definition_sha256=hashlib.sha256(definition.encode()).hexdigest(),raw_hex=raw.hex(),raw_sha256=hashlib.sha256(raw).hexdigest(),raw_event_id=event.get('event_id'),source_sequence=event.get('source_sequence'),source_sequence_scope=event.get('source_sequence_scope','unknown'))
    if kind in ('tf','tf_static'):
        rows=[]
        for index,v in enumerate(decoded):
            edges=[e for e in contract['tf_edges'] if (e['parent'],e['child'])==(v['frame_id'],v['child'])]
            if len(edges)!=1:raise ValueError('TF edge absent or ambiguous in required contract')
            edge=edges[0]
            row=dict(base,edge_id=edge['id'],parent=v['frame_id'],child=v['child'],translation_m=v['translation_m'],quaternion_xyzw=v['quaternion_xyzw'],transform_index=index,header_stamp_ns=v['stamp_ns'],stamp=v['stamp_ns']/1e9,unit=binding.get('translation_unit'),version=binding.get('tf_versions',{}).get(edge['id']))
            if kind=='tf_static':
                state=binding.get('static_validity',{}).get(edge['id'],{})
                row.update(valid_interval=state.get('interval'),validity_source=state.get('source'),latched=state.get('latched'),observed_before_window=state.get('observed_before_window'))
            rows.append(row)
        return rows
    v=decoded
    return [dict(base,names=v['names'],positions=v['positions'],header_frame_id=v['frame_id'],units=binding.get('joint_units'),stamp=v['stamp_ns']/1e9,header_stamp_ns=v['stamp_ns'],command_id=event.get('command_id'),accepted=event.get('accepted'),acceptance_source=event.get('acceptance_source'))]

def required_times_from_source_events(events,window):
    """Every admitted source/phase/pair event is a required host-time point."""
    times={window['start'],window['end']};seen=set()
    for e in events:
        if e.get('event') in ('source_begin','source_stage','source_end','source_complete_pair'):
            if not e.get('read_id') or e.get('monotonic_sec') is None:raise ValueError('source event time/read identity missing')
            t=e['monotonic_sec']
            if not window['start']<=t<=window['end']:raise ValueError('source trace outside context window including drain')
            times.add(t);seen.add(e['event'])
    if not {'source_begin','source_end'}<=seen:raise ValueError('source boundary trace absent')
    return sorted(times)
