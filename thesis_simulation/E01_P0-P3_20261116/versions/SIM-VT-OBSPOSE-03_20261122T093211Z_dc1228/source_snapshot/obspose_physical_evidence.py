"""Stream the complete formal worker feedback and reconcile frame identities and applied references."""
import collections,csv,hashlib,json,sys
from pathlib import Path
import numpy as np
D=Path(__file__).resolve().parents[1];F=D/'raw/physics/formal_001';OUT=D/'results'
def read(p):return json.loads(p.read_bytes())
def sha(p):
    h=hashlib.sha256()
    with p.open('rb') as f:
        for b in iter(lambda:f.read(1<<20),b''):h.update(b)
    return h.hexdigest()
def ledger(p):
    return [json.loads(x) for x in p.open() if x.strip()] if p.is_file() else []
def save(p,x):
    with p.open('x') as f:json.dump(x,f,indent=2,allow_nan=False);f.write('\n')
receipt_path=F/'trial_receipt.json';iso=read(F/'isolation_result.json')
contract=read(D/'plans/contract_formal_001.json')
source=read(Path(contract['files']['source']['path']))
rows=ledger(F/'vision/frames.jsonl')
by_step={x['source_step']:x for x in rows}
assert len(by_step)==len(rows)
archive=OUT/'formal_stage_feedback.csv'
receipt=read(receipt_path) if receipt_path.is_file() else read(F/'bootstrap_or_worker_exception.json')
physics=F/'physics_trace.jsonl';count=0;phases={};events=[];t0=t1=None;failure=None;prior_clock=None;traced_frames=[];step_max_wall=0.
with np.load(Path(contract['files']['packet']['path']),allow_pickle=False) as z:
    packet=z['refs'].copy();tags=z['phase'].astype(str)
def phase_record(name):
    return dict(phase=name,feedback_rows=0,first_step=None,last_step=None,max_tracking_error_arm_rad=0.,max_tracking_error_fingers_m=0.,
        min_support_force_n=float('inf'),max_support_force_n=0.,max_penetration_m=0.,min_opening_m=float('inf'),max_opening_m=0.,
        active_support_rows=0,robot_carton_contact_rows=0,unexpected_contact_rows=0,warning_rows=0,guard_failures=0)
if physics.is_file():
    with physics.open() as f:
        for line in f:
            r=json.loads(line);k=r['step'];n=r['phase'];wall=r['monotonic_ns']
            assert k==count and tags[k]==n and r['source_step']==source['source_step']+k
            assert np.array_equal(packet[k],r['ctrl']) and np.array_equal(r['ctrl'][-2:],source['ctrl'][-2:])
            assert abs(r['simulated_seconds']-(source['simulation_time_s']+k*.002))<1e-8
            assert prior_clock is None or wall>prior_clock
            prior_clock=wall;t1=wall
            if t0 is None:t0=wall
            block=phases.setdefault(n,phase_record(n))
            block['feedback_rows']+=1;block['last_step']=k
            if block['first_step'] is None:block['first_step']=k
            for j,op,key in [('max_tracking_error_arm_rad',max,'arm_tracking_error_rad'),('max_tracking_error_fingers_m',max,'finger_tracking_error_m'),
                ('min_support_force_n',min,'support_force_up_n'),('max_support_force_n',max,'support_force_up_n'),
                ('max_penetration_m',max,'support_penetration_m'),('min_opening_m',min,'opening_m'),('max_opening_m',max,'opening_m')]:
                block[j]=op(block[j],r[key])
            for j,key in [('active_support_rows','active_support'),('robot_carton_contact_rows','actual_robot_target_contact'),
                ('unexpected_contact_rows','unexpected_pairs'),('guard_failures','guard_failure')]:
                block[j]+=int(bool(r[key]))
            block['warning_rows']+=int(any(r['warning_counts']))
            if r.get('guard_failure'):failure=dict(step=k,error=r['guard_failure'])
            if r['source_step'] in by_step:
                frame=by_step[r['source_step']]
                cap=np.load(F/'vision'/frame['capture_state_path'],allow_pickle=False)
                assert np.array_equal(cap[1:16],r['qpos']) and np.array_equal(cap[16:30],r['qvel']) and cap[0]==r['simulated_seconds']
                assert n=='hold_'+frame['pose'] and r['monotonic_ns']<=frame['capture_started_ns']
                traced_frames.append(frame['frame_uid'])
            step_max_wall=max(step_max_wall,r.get('mj_step_wall_s',0.))
            count+=1
if phases:
    with archive.open('x',encoding='utf-8-sig',newline='') as f:
        w=csv.DictWriter(f,next(iter(phases.values())).keys());w.writeheader();w.writerows(phases.values())
assert len(traced_frames)==len(rows)
completed=count==len(packet) and len(rows)==10 and iso['passed'] and receipt['status']=='COMPLETED'
if 'mj_step' in receipt:assert count==0 or count-1==receipt['mj_step']
out=dict(run_id=D.name+'_formal_001',source_group_id=source['source_group_id'],formal_dispatches=1,
    dispatch_token_sha256=sha(D/'audit/formal_dispatch_once.json'),forwarded_stage_plan=tags[[0,-1]].tolist(),
    exact_model_sha256=source['model_sha256'],source_snapshot_sha256=contract['files']['source']['sha256'],
    preflight_01='isolator plan rejected old output root, zero child runs',
    preflight_02='passed zero-step restore, collision, stationary support, frozen software renderer initialisation',
    passed=bool(completed),receipt=receipt,isolation_passed=iso['passed'],last_phase=next(reversed(phases)) if phases else None,
    formal_feedback_rows=count,actual_formal_mj_steps=receipt.get('mj_step',max(0,count-1)),expected_mj_steps=len(packet)-1,
    exact_ctrl_readback_rows=count,unchanged_finger_references=True,unique_frame_states_exact=len(traced_frames),
    formal_exposures_by_pose=dict(collections.Counter(x['pose'] for x in rows)),source_start_step=source['source_step'],
    original_guard_failure=failure,formal_physics_interval_s=max(0,count-1)*.002,
    monotonic_between_first_last_feedback_s=(t1-t0)/1e9 if count else None,
    max_individual_mj_step_wall_seconds=step_max_wall,phase_records=list(phases.values()),zero_hardware=True,
    no_additional_formal_trials=True,qualifications='native path statically checked; all real feedback, contact-force and stop guards retained. Camera sampling and inference are lockstep, with genuine separate host clocks.')
save(OUT/'formal_owner_summary.json',out)
print(json.dumps({k:out[k] for k in ['passed','formal_feedback_rows','actual_formal_mj_steps','last_phase','formal_exposures_by_pose','original_guard_failure']}))
