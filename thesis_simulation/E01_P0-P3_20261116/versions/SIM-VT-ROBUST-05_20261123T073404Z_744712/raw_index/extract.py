"""Build row-aligned archived q/ctrl and clock datasets. Does not load a physics engine."""
import sys,csv,json,hashlib,itertools,os,concurrent.futures
from pathlib import Path
from collections import Counter
import numpy as np

D=Path(__file__).resolve().parents[1];V=D.parent;RAW=D/'raw_index'
VERS={'OBSPOSE03':'SIM-VT-OBSPOSE-03_','M3_ONLINE':'SIM-VT-M3-ONLINE-01_','M3_INDEP':'SIM-VT-M3-INDEP-01_','M3_REAPPEAR':'SIM-VT-M3-REAPPEAR-01_','CONTACT_COOBS':'SIM-VT-CONTACT-COOBS-01_','CONTROL_HANDOFF':'SIM-VT-CONTROL-HANDOFF-01_','G':'SIM-E04-B-GRIP-01_','TRACK_DIAG':'SIM-VT-OBSPOSE-03-TRACK-DIAG-01_','ROBUST03':'SIM-VT-ROBUST-03_','ROBUST04A':'SIM-VT-ROBUST-04A_','ROBUST04':'SIM-VT-ROBUST-04_','ROBUST03A':'SIM-VT-ROBUST-03A_','ROBUST02':'SIM-VT-ROBUST-02_'}
ROOTS={k:next(V.glob(v+'*')) for k,v in VERS.items()}
def sha(path):
    h=hashlib.sha256()
    with path.open('rb') as f:
        for bk in iter(lambda:f.read(2**20),b''):h.update(bk)
    return h.hexdigest()
def writejson(path,js):path.write_text(json.dumps(js,ensure_ascii=False,allow_nan=False,indent=2)+'\n')
def table(path,rr):
    with path.open('w',encoding='utf-8-sig',newline='') as h:
        w=csv.DictWriter(h,list(rr[0]));w.writeheader();w.writerows(rr)
def source(root,rel,files):
    p=root/rel; expected=next(li.split('  ',1)[0] for li in (root/'SHA256SUMS').read_text().splitlines() if li.split('  ',1)[-1]==rel)
    actual=sha(p);assert actual==expected,p
    files[str(p)]=dict(actual_sha256=actual,expected_sha256=expected,bytes=p.stat().st_size)
    return p
def jsonsrc(root,rel,files):return json.loads(source(root,rel,files).read_text())
def fd(x,time):
    out=np.full(x.shape,np.nan);out[1:]=np.diff(x,axis=0)/np.diff(time)[:,None];return out
def uid(s):
    tag=s.split('_SETTLE')[0];return 'G' if len(tag)==2 and tag.startswith('G') else tag
def metadata(sub,r,grip,settle,root,files):
    if grip:
        # Frozen r27 same checkpoint (historically designated motion_stage); physical runs, one init lineage.
        protocol=jsonsrc(root,'configs/protocol.json',files)
        init='r27:'+protocol['motion_stage_sha256'];group='r27_shared_close_stage:'+protocol['motion_stage_sha256']
        return group,init,'shared_checkpoint_'+sub,None
    g=r['source_group_id']
    init=r.get('initialization_group_id')
    if not init:
        if sub.startswith('OBSPOSE03') or settle:
            if sub.startswith('OBSPOSE03'):hold='audit/init/independent_camera_settled/observed_start.json'
            else:hold=None
            if hold:init=jsonsrc(root,hold,files).get('initialization_group_id')
            else:init=g.replace('_physical_source_01','_fresh_init_01')
        else:init='inherited:'+g
    return g,init,('preparatory_settle' if settle else 'formal_trajectory'),r.get('continuation_of')
def source_files(sub):
    f={};g=uid(sub);root=ROOTS[g];grip=g=='G';settle=sub.endswith('_SETTLE')
    if grip:
        prefix='runs/'+sub+'/physics';rel=prefix+'/round_00/trajectory.jsonl';events=prefix+'/research/grip_receipts.jsonl'
    elif settle:
        rel='raw/independent_settled/trajectory.jsonl';events=None
    elif sub=='OBSPOSE03':
        rel='raw/physics/formal_001/physics_trace.jsonl';events=None
    elif sub=='CONTROL_HANDOFF':
        rel='raw/hold/trajectory.jsonl';events=None
    else:
        rel='raw/contact_attempt_001/trajectory.jsonl';events='raw/contact_attempt_001/decisions/stop_receipts.jsonl'
    p=source(root,rel,f);evrows=[]
    if events:
        ep=source(root,events,f)
        for line in ep.open():
            if line.strip():evrows.append(json.loads(line))
    with p.open() as h:
        first=json.loads(next(h));h.seek(0)
        group,init,kind,continuation=metadata(sub,first,grip,settle,root,f)
        # Preallocation avoids retaining the deep physics JSON objects in memory.
        n=sum(1 for _ in h);h.seek(0)
        A={k:np.empty((n,8),float) for k in ['q_actual','v_actual','ctrl','actuator_force']}
        A.update({k:np.empty(n,dtype=np.int64) for k in ['local_step','source_step','monotonic_ns','reference_index']})
        A.update({k:np.full(n,np.nan) for k in ['sim_time_s','left_contact_force_n','right_contact_force_n','min_reported_robot_contact_dist_m','clearance_m','opening_m']})
        phase=[];pairs=[];fail=[]
        for i,l in enumerate(h):
            r=json.loads(l);m=r['measurement'] if grip else r
            if grip:
                keys=('joint_qpos','joint_qvel','ctrl','actuator_force')
                step=r['round_step'];ss=step;tm=r['simulation_time_sec'];wall=r['producer_monotonic_ns'];ix=-1
            else:
                keys=('robot_qpos','robot_qvel','actuator_position_reference','actuator_force')
                step=r['step'];ss=r.get('source_step',step);tm=r.get('simulation_time_s',r['simulated_seconds']);wall=r['monotonic_ns'];ix=r.get('applied_reference_index')
            for k,v in zip(['q_actual','v_actual','ctrl','actuator_force'],keys):A[k][i]=m[v]
            if not grip and 'ctrl' in r:assert np.array_equal(A['ctrl'][i],r['ctrl'])
            A['local_step'][i]=step;A['source_step'][i]=ss;A['sim_time_s'][i]=tm;A['monotonic_ns'][i]=wall;A['reference_index'][i]=-1 if ix is None else ix
            A['opening_m'][i]=m.get('aperture_m' if grip else 'opening_m',np.nan)
            phase.append(str(r.get('phase',r.get('stage','UNRECORDED'))))
            fail.append(str(r.get('guard_failure') or ''))
            contacts=m['contact_pairs' if grip else 'all_pairs']
            pc=set();forces={'Link7':0.,'Link8':0.};rob_min=np.inf
            for c in contacts:
                a,b=c['body1'],c['body2'];pc.add('/'.join(sorted([a,b])))
                if any(j.startswith('Link') or j in ['Grasp_base','base_link'] for j in (a,b)):rob_min=min(rob_min,float(c['distance_m']))
                if 'diagnostic_target' in [a,b]:
                    peer=b if a=='diagnostic_target' else a
                    if peer in forces:forces[peer]+=max(0.,float(c['normal_force_n']))
            A['left_contact_force_n'][i]=forces['Link7'];A['right_contact_force_n'][i]=forces['Link8']
            A['min_reported_robot_contact_dist_m'][i]=rob_min if np.isfinite(rob_min) else np.nan
            pairs.append('|'.join(sorted(pc)))
        assert np.all(np.diff(A['local_step'])==1) and np.all(np.diff(A['source_step'])==1)
        assert np.allclose(np.diff(A['sim_time_s']),.002,rtol=0,atol=1e-10)
        A['q_error']=A['q_actual']-A['ctrl'];A['v_ref']=fd(A['ctrl'],A['sim_time_s']);A['a_ref']=fd(A['v_ref'],A['sim_time_s']);A['a_actual']=fd(A['v_actual'],A['sim_time_s']);A['v_error']=A['v_actual']-A['v_ref'];A['a_error']=A['a_actual']-A['a_ref']
        A['phase']=np.array(phase);A['collision_pair']=np.array(pairs);A['guard_failure']=np.array(fail)
        A['validity']=np.isfinite(A['q_error']).all(1)&np.isfinite(A['v_actual']).all(1)
        A['monotonic_sequence_ok']=np.r_[True,np.diff(A['monotonic_ns'])>=0]
        A['source_group_id']=np.array(group);A['trial_id']=np.array(first.get('run_id',sub));A['initialization_group_id']=np.array(init)
        A['controller_output']=A['ctrl']
        evmap=dict(stop_request=['request_origin','stop_request_origin'],stop_received=['stop_received'],reference_frozen=['hold_reference_written'],motion_stopped=['physical_stop_confirmed'])
        event_out=[]
        for k,items in evmap.items():
            values=np.full(n,-1 if not events else 0,dtype=np.int8)
            for event in evrows:
                if event['event'] not in items:continue
                st=event.get('source_step',event.get('step'))
                hit=A['source_step']==st;assert np.count_nonzero(hit)==1,(sub,event)
                values[hit]=1
            A[k]=values
        for event in evrows:
            event_out.append(dict(event=event['event'],source_step=event.get('source_step',event.get('step')),sim_time_s=event.get('simulation_time_s',event.get('time_s')),event_wall_ns=event.get('wall_ns'),scope=event.get('scope'),source_path=events))
        B={k:(v[A['local_step']>0] if v.ndim>0 else v) for k,v in A.items() if k not in ['q_error']}
        B['e8']=A['q_error'][A['local_step']>0]
        assert B['validity'].all()
        file=RAW/(sub+'.npz');temp=RAW/(sub+'.tmp.npz');np.savez_compressed(temp,**B);temp.replace(file)
        fields=dict(source_group_id=group,trial_id=first.get('run_id',sub),source_step='source_step; Gx round_step',simulation_time='sim_time_s',monotonic_time='monotonic_ns in source producer process; no cross-process arithmetic',reference_index='reference_index (-1 missing)',q_reference='ctrl[:,:6]',q_actual='q_actual[:,:6]',q_error='e8[:,:6]',dq_reference='v_ref[:,:6] one-sided finite difference',dq_actual='v_actual[:,:6]',dq_error='v_error[:,:6]',left_finger_reference='ctrl[:,6]',right_finger_reference='ctrl[:,7]',left_finger_actual='q_actual[:,6]',right_finger_actual='q_actual[:,7]',left_finger_error='e8[:,6]',right_finger_error='e8[:,7]',controller_output='controller_output=8 actually written position references, no separate torque request recorded',actuator_force='actuator_force[:,0:8], N m or N',collision_pair='collision_pair observed contact bodies only; separated by |',clearance='clearance_m=NaN: native all-pair positive dynamic distance unobserved; signed distance only on recorded contact pairs in min_reported_robot_contact_dist_m',stop_request='tri-state event pulse -1 unavailable / 0 no event this step / 1 recorded',stop_received='same',reference_frozen='actual hold_reference_written event; scope may be fingers only',motion_stopped='recorded physical_stop_confirmed event; not universally verified eight-axis stop',validity='finite q actual, ctrl, velocities; per-field presence inspected independently')
        sha_out=sha(file)
        meta=dict(id=sub,version=root.name,kind=kind,group=group,init=init,trial=first.get('run_id',sub),continuation=continuation,source_model=first.get('model_sha256'),raw_records=n,integrated_rows=len(B['e8']),reset_rows=n-len(B['e8']),wall_nonmonotonic_count=int(np.sum(~B['monotonic_sequence_ok'])),source_start=int(B['source_step'][0]),source_end=int(B['source_step'][-1]),sim_from_s=float(B['sim_time_s'][0]),sim_to_s=float(B['sim_time_s'][-1]),phases=dict(Counter(B['phase'].tolist())),last_guard=fail[-1],is_independent_source_group=first.get('is_independent_source_group'),raw_sha256=sha_out,raw_npz=str(file.relative_to(D)),source_files=f,events=event_out,field_map=fields,recorded_ref_index_rows=int((B['reference_index']>=0).sum()),recorded_full_clearance_rows=0,written_reference_vs_offline_ref='direct from step measurement; no future interpolation')
        writejson(RAW/(sub+'.json'),meta)
        print(sub,len(B['e8']),group,flush=True)
def main():
    ids=sys.argv[1:] or ['OBSPOSE03','M3_ONLINE','M3_INDEP','M3_REAPPEAR','CONTACT_COOBS','CONTROL_HANDOFF','G0','G1','G2','G3','G4','OBSPOSE03_SETTLE','M3_INDEP_SETTLE','M3_REAPPEAR_SETTLE']
    with concurrent.futures.ProcessPoolExecutor(max_workers=2) as pool:
        for _ in pool.map(source_files,ids):pass
if __name__=='__main__':main()
