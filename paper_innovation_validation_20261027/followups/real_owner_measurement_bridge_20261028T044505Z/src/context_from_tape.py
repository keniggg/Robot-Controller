"""Derive context rows from actual archived bytes, not a caller's replacement."""
import json
from pathlib import Path
from bridge_contract import sha,path_without_alias
from context_adapter import rows_from_callback
def derive(root,contract,bindings,control):
    root=Path(root);payload=root/'payload';raw_tape=(payload/'events.jsonl').read_bytes()
    tape=[json.loads(s) for s in raw_tape.splitlines()];errors=[]
    times=[r['monotonic_sec'] for r in tape if r.get('event') in ('source_begin','source_stage','source_end','source_complete_pair')]
    e=dict(source_kind=control['source_kind'],simulation_only=control['source_kind']=='synthetic_fixture',owner_id=control['owner_id'],control_owner_id=bindings.get('control_owner_id'),clock_epoch=control['clock_epoch'],window=dict(start=min(times),end=max(times)) if times else None,required_times=times,clock_maps=bindings.get('clock_maps',[]),transforms=[],accepted_feedback=[],sdk_command=[],stationary_gate=[],raw_tape_sha256=sha(raw_tape))
    def attachment(event,name):
        row=event.get('attachments',{}).get(name)
        if not row:raise ValueError('required raw attachment missing: '+name)
        p=path_without_alias(payload/row['file'])
        if payload not in p.parents:raise ValueError('attachment outside payload')
        raw=p.read_bytes()
        if sha(raw)!=row['sha256']:raise ValueError('attachment SHA differs')
        return raw
    for event in tape:
        if event.get('event')=='measurement_start':
            g=event.get('initial_gate',{});e['stationary_gate'].append(dict(value=g.get('value'),owner_id=g.get('owner_token'),observed_monotonic=g.get('observed_monotonic'),source=g.get('source')))
        if event.get('event')=='encoder_qualification':e['stationary_gate'].append(dict(value=event['value'],owner_id=event['owner_token'],observed_monotonic=event['observed_monotonic'],source=event['source']))
        if event.get('event')!='context':continue
        kind=event['kind']
        try:
            raw=attachment(event,kind+'.rosmsg');definition=attachment(event,kind+'.definition.msg').decode()
            b=dict(bindings.get('streams',{}).get(kind,{}),camera_owner_id=control['owner_id'],control_owner_id=bindings.get('control_owner_id'),clock_epoch=control['clock_epoch'])
            # Command acknowledgements are an explicit correlation input, never
            # invented from a JointState header sequence or unchanged position.
            correlation=bindings.get('command_correlations',{}).get(str(event['sequence']),{})
            src=dict(message_type=event['message_type'],md5=event['md5sum'],publisher=event['publisher'],received_monotonic=event['received_monotonic'],sequence=event['sequence'],event_id=event['writer_seq'],**correlation)
            rows=rows_from_callback(kind,raw,definition,src,b,contract)
            if kind=='tf_static':
                for row in rows:row['latched']=event.get('connection_header',{}).get('latching')=='1'
            e['transforms' if kind in ('tf','tf_static') else kind].extend(rows)
        except (ValueError,KeyError,TypeError,OSError) as exc:errors.append(dict(sequence=event['sequence'],kind=kind,reason=str(exc)))
    return e,errors
