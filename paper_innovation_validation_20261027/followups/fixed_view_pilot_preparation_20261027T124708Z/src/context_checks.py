"""Pure checks over detached evidence. No TF lookup, device calls or fitting.

Times are normalized to a named monotonic clock only by supplied, sourced
clock maps. Missing policies/evidence stay unknown; observed violations fail.
"""
import hashlib,json,math
from wire_content import decode,WireError

def finite(x):return type(x) in (int,float) and math.isfinite(x)
def vector(x,n):return isinstance(x,list) and len(x)==n and all(finite(v) for v in x)
def digest(x):return hashlib.sha256(x).hexdigest()
def canonical(x):return json.dumps(x,sort_keys=True,separators=(',',':'),allow_nan=False).encode()
class Report:
    def __init__(self):self.issues=[];self.measurements={}
    def add(self,code,status='unknown',detail=None):self.issues.append(dict(code=code,status=status,detail=detail))
    def finish(self):
        return dict(status='fail' if any(i['status']=='fail' for i in self.issues) else 'unknown' if self.issues else 'pass',issues=self.issues,measurements=self.measurements,physical_stationarity_verified=False,geometric_accuracy_verified=False)

def check_context(contract,evidence):
    r=Report()
    try:_check(contract,evidence,r)
    except (KeyError,TypeError,ValueError,IndexError,OverflowError) as exc:r.add('malformed_context','fail',str(exc))
    return r.finish()

def _check(c,e,r):
    if e.get('source_kind') not in ('synthetic_fixture','live_observer'):
        r.add('context_source_kind_missing');return
    synthetic=e['source_kind']=='synthetic_fixture'
    if synthetic and e.get('simulation_only') is not True:r.add('simulation_not_marked','fail')
    window=e.get('window')
    if not window or not vector([window.get('start'),window.get('end')],2) or window['end']<window['start']:
        r.add('window_missing_or_invalid');return
    a,b=window['start'],window['end']
    required=e.get('required_times')
    if not isinstance(required,list) or not required or any(not finite(t) or not a<=t<=b for t in required):
        r.add('read_stage_times_missing_or_invalid');required=[]
    times=sorted(set([a,b]+required))
    owner=e.get('owner_id');epoch=e.get('clock_epoch');clock=c.get('monotonic_clock')
    if not owner or not epoch or not clock:r.add('owner_or_clock_identity_missing')
    def budget(name):
        item=c.get('policies',{}).get(name,{})
        x=item.get('value')
        if not finite(x) or x<0 or not item.get('source'):
            r.add('policy_pending:'+name);return None
        if not synthetic and item.get('scope')=='synthetic_fixture':
            r.add('synthetic_policy_used_as_real:'+name,'fail');return None
        return x
    max_unc=budget('max_clock_uncertainty_sec')
    qtol=budget('quaternion_norm_tolerance')
    def normalized(row):
        t=row.get('stamp');arrival=row.get('arrival_monotonic')
        if not finite(t) or not finite(arrival):r.add('message_time_missing');return None
        if row.get('clock_epoch')!=epoch:r.add('clock_epoch_changed','fail');return None
        domain=row.get('clock_domain');maps=[m for m in e.get('clock_maps',[]) if m.get('domain')==domain]
        if len(maps)!=1:r.add('clock_map_missing_or_ambiguous:'+str(domain));return None
        m=maps[0]
        if (m.get('target')!=clock or m.get('epoch')!=epoch or not m.get('source') or
                not vector([m.get('scale'),m.get('offset'),m.get('uncertainty_sec')],3) or m['scale']<=0 or m['uncertainty_sec']<0):
            r.add('clock_map_invalid','fail');return None
        if not synthetic and m.get('synthetic') is True:r.add('synthetic_clock_map_as_real','fail')
        valid=m.get('valid_source_interval')
        if not vector(valid,2) or not valid[0]<=t<=valid[1]:r.add('clock_map_outside_validity','fail');return None
        u=m['uncertainty_sec']
        if max_unc is not None and u>max_unc:r.add('clock_uncertainty_exceeded','fail')
        n=t*m['scale']+m['offset']
        if n-u>arrival:r.add('message_from_future','fail')
        r.measurements.setdefault('arrival_latency_intervals_sec',[]).append([arrival-n-u,arrival-n+u])
        return n,u,arrival
    def metadata(row,publisher,kind):
        if row.get('owner_id')!=owner or row.get('publisher')!=publisher:
            r.add('wrong_owner_or_publisher:'+kind,'fail')
        raw=row.get('raw_hex')
        mc=c.get('message_contracts',{}).get(kind,{})
        if not all(mc.get(k) for k in ('message_type','md5','definition_sha256','source')):
            r.add('message_contract_pending:'+kind)
        elif (row.get('message_type'),row.get('md5'),row.get('message_definition_sha256'))!=(mc['message_type'],mc['md5'],mc['definition_sha256']):
            r.add('message_schema_mismatch:'+kind,'fail')
        if not raw or not row.get('message_type') or not row.get('message_definition_sha256'):
            r.add('message_raw_or_definition_missing:'+kind)
        else:
            try:raw=bytes.fromhex(raw)
            except ValueError:r.add('message_raw_invalid:'+kind,'fail');raw=b''
            if digest(raw)!=row.get('raw_sha256'):r.add('message_raw_sha_mismatch:'+kind,'fail')
            definition=row.get('message_definition')
            if not isinstance(definition,str) or digest(definition.encode())!=row.get('message_definition_sha256'):
                r.add('message_definition_sha_mismatch:'+kind,'fail')
            try:
                decoded=decode(raw,row.get('message_type'))
                if kind in ('tf','tf_static'):
                    index=row.get('transform_index')
                    if type(index)!=int or not 0<=index<len(decoded):raise WireError('transform index absent/outside message')
                    v=decoded[index]
                    if (v['frame_id'],v['child'],v['translation_m'],v['quaternion_xyzw'])!=(row.get('parent'),row.get('child'),row.get('translation_m'),row.get('quaternion_xyzw')):
                        raise WireError('TF content differs from wire')
                else:
                    v=decoded
                    if (v['names'],v['positions'])!=(row.get('names'),row.get('positions')):raise WireError('joint content differs from wire')
                    jc=c.get('joint_contracts',{}).get(kind,{})
                    if v['frame_id']!=jc.get('header_frame_id'):raise WireError('joint header frame differs from stream contract')
                if row.get('header_stamp_ns')!=v['stamp_ns'] or row.get('stamp')!=v['stamp_ns']/1e9:
                    raise WireError('header time differs from detached stamp')
            except (WireError,UnicodeError,IndexError,KeyError,TypeError) as exc:r.add('wire_content_invalid:'+kind,'fail',str(exc))
        if not isinstance(row.get('observer_seq'),int):r.add('observer_sequence_missing:'+kind)
    def cover(rows,kind,publisher):
        gap=budget(kind+'_max_gap_sec');age=budget(kind+'_max_age_sec')
        if not rows:r.add('stream_missing:'+kind);return
        ns=[];seq=[]
        for row in rows:
            metadata(row,publisher,kind)
            n=normalized(row)
            if n:ns.append(n)
            seq.append(row.get('observer_seq'))
        if any(type(s)!=int for s in seq) or any(y<=x for x,y in zip(seq,seq[1:])):r.add('duplicate_or_out_of_order_observer:'+kind,'fail')
        if any(y[0]<=x[0] or y[2]<x[2] for x,y in zip(ns,ns[1:])):r.add('timestamp_reorder_or_clock_jump:'+kind,'fail')
        if len(ns)!=len(rows):return
        if ns[0][0]+ns[0][1]>a or ns[-1][0]-ns[-1][1]<b:r.add('window_not_bracketed:'+kind,'fail')
        intervals=[y[0]-x[0]+x[1]+y[1] for x,y in zip(ns,ns[1:]) if x[0]<=b and y[0]>=a]
        r.measurements[kind+'_max_observed_gap_sec']=max(intervals,default=None)
        if gap is not None and any(x>gap for x in intervals):r.add('coverage_gap:'+kind,'fail')
        if age is not None:
            for t in times:
                candidates=[n for n in ns if n[0]+n[1]<=t and n[2]<=t]
                if not candidates or t-(candidates[-1][0]-candidates[-1][1])>age:
                    r.add('stale_or_unavailable_at_required_time:'+kind,'fail',t)
                    break
    roles=c.get('roles',{});needed=('reference','tcp','mount','color_optical','depth_optical')
    if any(not isinstance(roles.get(k),str) or not roles[k] for k in needed):
        r.add('required_frame_roles_pending');return
    if len(set(roles.values()))!=len(roles):r.add('ambiguous_frame_roles','fail')
    edges=c.get('tf_edges',[])
    if not edges:r.add('required_tf_edges_pending');return
    ids=[edge.get('id') for edge in edges]
    if len(set(ids))!=len(ids):r.add('ambiguous_tf_edge_ids','fail')
    child_parent={};graph={}
    for edge in edges:
        p,ch=edge.get('parent'),edge.get('child')
        if not p or not ch or p==ch or not edge.get('source') or not edge.get('publisher'):
            r.add('tf_edge_contract_incomplete');continue
        if ch in child_parent:r.add('multiple_tf_parents','fail',ch)
        child_parent[ch]=p;graph.setdefault(p,set()).add(ch);graph.setdefault(ch,set()).add(p)
    for ch in child_parent:
        seen=set();x=ch
        while x in child_parent:
            if x in seen:r.add('tf_cycle','fail');break
            seen.add(x);x=child_parent[x]
    seen=set();todo=[roles['reference']]
    while todo:
        x=todo.pop()
        if x in seen:continue
        seen.add(x);todo.extend(graph.get(x,()))
    if any(v not in seen for v in roles.values()):r.add('required_tf_chain_disconnected','fail')
    actual=e.get('transforms',[])
    if any(t.get('edge_id') not in ids for t in actual):r.add('unexpected_tf_edge','fail')
    for edge in edges:
        eid=edge['id'];rows=[t for t in actual if t.get('edge_id')==eid]
        if not rows:r.add('tf_edge_missing:'+eid);continue
        for row in rows:
            if (row.get('parent'),row.get('child'),row.get('unit'),row.get('version'))!=(edge['parent'],edge['child'],'m',edge.get('version')):
                r.add('tf_direction_unit_or_version:'+eid,'fail')
            if not edge.get('version'):r.add('tf_version_pending:'+eid)
            q=row.get('quaternion_xyzw');tr=row.get('translation_m')
            if not vector(q,4) or not vector(tr,3) or sum(v*v for v in (q or []))<=0:
                r.add('invalid_transform_content:'+eid,'fail')
            elif qtol is not None and abs(math.sqrt(sum(v*v for v in q))-1)>qtol:r.add('quaternion_not_unit:'+eid,'fail')
        if edge.get('kind')=='static':
            for row in rows:
                metadata(row,edge['publisher'],'tf_static')
                if (row.get('valid_interval') is None or not vector(row['valid_interval'],2) or
                    row['valid_interval'][0]>a or row['valid_interval'][1]<b or not row.get('validity_source')):
                    r.add('static_validity_missing:'+eid)
                if row.get('latched') is not True or row.get('observed_before_window') is not True:r.add('static_latch_or_start_unknown:'+eid)
                if row.get('clock_epoch')!=epoch:r.add('static_clock_epoch_changed','fail')
                if not finite(row.get('arrival_monotonic')) or row['arrival_monotonic']>a:r.add('static_arrived_after_window:'+eid,'fail')
            if len({canonical([x.get('translation_m'),x.get('quaternion_xyzw'),x.get('version')]) for x in rows})!=1:r.add('static_transform_changed:'+eid,'fail')
        elif edge.get('kind')=='dynamic':cover(rows,'tf',edge['publisher'])
        else:r.add('tf_edge_kind_pending:'+eid)
    for kind in ('accepted_feedback','sdk_command'):
        jc=c.get('joint_contracts',{}).get(kind,{})
        joints=jc.get('names');units=jc.get('units')
        if (not isinstance(joints,list) or not joints or len(set(joints))!=len(joints) or not isinstance(units,list) or len(units)!=len(joints)
                or not jc.get('header_frame_id') or not jc.get('source')):
            r.add('joint_contract_pending:'+kind);continue
        rows=e.get(kind,[]);publisher=c.get('publishers',{}).get(kind)
        if not publisher:r.add('publisher_pending:'+kind)
        cover(rows,kind,publisher)
        for row in rows:
            if row.get('names')!=joints or row.get('units')!=units or not vector(row.get('positions'),len(joints)):
                r.add('joint_content_invalid:'+kind,'fail')
            if row.get('control_owner_id')!=e.get('control_owner_id') or not e.get('control_owner_id'):r.add('control_owner_missing_or_changed:'+kind,'fail')
            if kind=='accepted_feedback' and (row.get('accepted') is not True or not row.get('acceptance_source') or not row.get('command_id')):
                r.add('feedback_acceptance_unknown')
            if kind=='sdk_command' and not row.get('command_id'):r.add('command_identity_missing')
        if kind=='sdk_command' and rows:
            if len({canonical([x.get('names'),x.get('positions')]) for x in rows})!=1:r.add('continuous_command_changed','fail')
    cmd={x.get('command_id') for x in e.get('sdk_command',[])}
    if any(x.get('command_id') not in cmd for x in e.get('accepted_feedback',[])):r.add('feedback_not_bound_to_command','fail')
    gates=e.get('stationary_gate',[])
    if not gates:r.add('original_stationary_gate_missing')
    for t in times:
        usable=[g for g in gates if finite(g.get('observed_monotonic')) and g['observed_monotonic']<=t]
        if not usable or t-usable[-1]['observed_monotonic']>.25:
            r.add('original_gate_cache_stale_or_missing','fail',t);continue
        g=usable[-1]
        if g.get('value') is not True or g.get('owner_id')!=owner or g.get('source')!='existing_gate_single_evaluation':
            r.add('original_gate_unqualified_or_unbound','fail')
    r.measurements['encoder_cache_max_age_sec']=.25
    r.measurements['encoder_cache_source']='previous src/passive/passive_runtime.py:start, original >.25 check; unchanged, not a new motion threshold'
    r.measurements['clock_semantics']='normalized sample times, not assumed exposure times; no TF interpolation or new stationarity decision'
