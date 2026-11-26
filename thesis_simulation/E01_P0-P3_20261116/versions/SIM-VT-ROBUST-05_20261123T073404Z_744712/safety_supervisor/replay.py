"""Replay archived positions, references, and observed visual/tactile consumer logs. No plant API."""
import csv, gzip, hashlib, json, sys
from collections import Counter
from pathlib import Path
import numpy as np
from supervisor import ORDER, Policy, Supervisor

root=Path(__file__).resolve().parents[1]
out=root/'tests'/'archival_replay'
out.mkdir(exist_ok=True)
def digest(p):
    h=hashlib.sha256()
    with p.open('rb') as f:
        for b in iter(lambda:f.read(1024*1024),b''):h.update(b)
    return h.hexdigest()
def verified(parent,path):
    rel=path.relative_to(parent).as_posix()
    entries=dict((line[66:],line[:64]) for line in (parent/'SHA256SUMS').read_text().splitlines() if len(line)>66)
    actual=digest(path)
    assert entries[rel]==actual,(path,actual)
    return actual
def ns(t):
    return int(round(t*1e9)) if t is not None and np.isfinite(t) and t>=0 else None
def rows(stream):
    if stream:
        for line in stream:yield json.loads(line)
def stamp(s,d,domain):
    if s is None or d is None:return None
    return dict(clock_id=domain,sample_ns=ns(s),delivered_ns=ns(d))
def savej(p,v):
    with p.open('w',encoding='utf-8') as f:json.dump(v,f,ensure_ascii=False,indent=2,allow_nan=False)
traj=next(root.parent.glob('SIM-VT-ROBUST-02_*'))/'candidate_paths/B/trajectory.npz'
path_sha=verified(traj.parents[2],traj)
policy=Policy(path_sha256=path_sha,reference_count=37617,step_ns=2_000_000,scenario='ARCHIVED_NON_METHOD_B_INPUTS',vision_age_ns=200000000,tactile_age_ns=40000000)
savej(out/'policy.json',policy.__dict__)
summaries=[]
for p in sorted((root/'raw_index').glob('*.npz')):
    spec=json.loads(p.with_suffix('.json').read_text())
    assert digest(p)==spec['raw_sha256']
    parent=root.parent/spec['version']
    candidate=parent/'raw/contact_attempt_001/decisions/coobservation_candidate.jsonl'
    use_consumer=p.stem in ('CONTACT_COOBS','M3_ONLINE','M3_INDEP','M3_REAPPEAR')
    consumer_hash=verified(parent,candidate) if use_consumer else None
    binary=np.load(p,allow_pickle=False)
    q,u,dq,steps,idx,times,wall=(binary[k] for k in ('q_actual','ctrl','v_actual','source_step','reference_index','sim_time_s','monotonic_ns'))
    binary.close()
    decisions=Counter();reasons={};nsamples=Counter();unknown=0
    supervisor=Supervisor(policy); domain=spec['trial']+'/'+spec['id']+'/sim'
    stream=candidate.open() if use_consumer else None
    lines=rows(stream); following=next(lines,None); last=None
    last_log_step=-1;group_wall=-1
    with gzip.open(out/(p.stem+'.csv.gz'),'wt',newline='',encoding='utf-8') as dest:
        writer=csv.writer(dest)
        writer.writerow(['source_step','source_sim_ns','producer_wall_ns','reference_index','last_observed_consumer_step','last_consumer_wall_ns','visual_frame_id','tactile_id','decision','reason_set_id','unknown','common_error_m','differential_error_m','dispatch','permission'])
        for i in range(len(steps)):
            k=int(steps[i]);w=int(wall[i]);sim=ns(times[i])
            while following is not None and following['source_step']<=k and w>=following['monotonic_ns']:
                assert following['run_id']==spec['trial'] and following['monotonic_ns']>=group_wall and following['source_step']>=last_log_step
                last=following;group_wall=last['monotonic_ns'];last_log_step=last['source_step'];following=next(lines,None)
            row=dict(step=k,index=None,sim_ns=sim,wall_ns=w if w>=0 else None,clock_id=domain,axis_order=ORDER,
                     actual=q[i].tolist(),reference=u[i].tolist(),velocity=dq[i].tolist())
            # Archived controller paths are distinct from Method B. A source reference index is descriptive only.
            # No attribute asserts the observed reference was dispatched along Method B.
            vis={};touch={}
            if last is not None:
                vis=last.get('visual',{}).get('V1') or {};touch=last.get('sensed_tactile') or {}
                if vis.get('receive_ns') is not None and vis.get('consume_ns') is not None:
                    assert vis['receive_ns']<=vis['consume_ns']<=last['monotonic_ns']
                row.update(vision_stamp=stamp(vis.get('sample_sim_s'),vis.get('delivery_sim_s'),domain),
                           tactile_stamp=stamp(touch.get('sample_time_s'),touch.get('delivery_time_s'),domain),
                           vision_state=vis.get('q2_state') if vis.get('available') else 'UNAVAILABLE',
                           tactile_state='VALID' if touch.get('usable') else touch.get('status','UNKNOWN'))
            result=supervisor.evaluate(row)
            assert not result['physical_motion_permission'] and not result['actuator_dispatch'] and result['decision']!='ALLOW'
            nsamples['known_visual_delivery']+=int(bool(row.get('vision_stamp')))
            nsamples['known_tactile_delivery']+=int(bool(row.get('tactile_stamp')))
            nsamples['producer_wall_missing']+=int(w<0)
            decisions[result['decision']]+=1;unknown+=int(result['unknown'])
            key=tuple(result['reasons'])
            if key not in reasons:reasons[key]=len(reasons)
            writer.writerow([k,sim,w,int(idx[i]),last_log_step if last is not None else None,group_wall if last is not None else None,
                vis.get('frame_id'),touch.get('sample_id'),result['decision'],reasons[key],int(result['unknown']),result['common_error_m'],result['differential_error_m'],0,0])
    if stream:stream.close()
    savej(out/(p.stem+'_reasons.json'),{v:k for k,v in reasons.items()})
    summaries.append(dict(source=p.stem,kind=spec['kind'],group=spec['group'],trial=spec['trial'],rows=len(steps),unknown=unknown,decisions=decisions,
        grants=0,actuator_writes=0,consumer_file=str(candidate) if stream else None,consumer_sha256=consumer_hash,npz_sha256=spec['raw_sha256'],**nsamples))
savej(out/'summary.json',summaries)
print(sum(x['rows'] for x in summaries),len(summaries),len(set(x['group'] for x in summaries)),sum(x['known_visual_delivery'] for x in summaries),sum(x['known_tactile_delivery'] for x in summaries))
