"""Independent, streaming readback of actual physics steps and exposures; no forward calls."""
import json
import hashlib
from pathlib import Path
from collections import Counter
from make_windows_handoff import file_digest

ROOT=Path(__file__).resolve().parents[1]
def read(p):return json.loads(p.read_text())
def entries(p):
    if p.is_file():
        with p.open() as f:
            for line in f:
                if line.strip():yield json.loads(line)
def verify():
    run=ROOT/'raw/physics/formal_001'
    trace=run/'physics_trace.jsonl';receipt=run/'trial_receipt.json'
    framespath=run/'vision/frames.jsonl'
    frames=list(entries(framespath))
    frames_by_step={r['source_step']:r for r in frames}
    selected=[];phases=Counter();errors=[];ncontact=0;nsupport=0;n=0;first=None;last=None
    clock_prev=None;finger_refs=set();ids=set()
    for r in entries(trace):
        n+=1
        if first is None:first=r
        if last is not None:
            assert r['source_step']==last['source_step']+1
            assert abs(r['simulation_time_s']-last['simulation_time_s']-.002)<1e-10
            assert r['monotonic_ns']>=last['monotonic_ns']
        last=r
        if r['guard_failure']:errors.append(dict(step=r['source_step'],reason=r['guard_failure']))
        phases[r['phase']]+=1;ncontact+=bool(r['actual_robot_target_contact']);nsupport+=bool(r['active_support'])
        finger_refs.add(tuple(r['ctrl'][-2:]))
        if r['source_step'] in frames_by_step:
            obs=frames_by_step[r['source_step']]
            assert abs(r['simulation_time_s']-obs['source_time_s'])<1e-10 and r['phase']=='hold_'+obs['pose'] and r['run_id']==obs['run_id']
            assert obs['capture_started_ns']<=obs['capture_complete_ns']<=obs['rgbd_persisted_ns']
            assert clock_prev is None or clock_prev <= obs['capture_started_ns']
            clock_prev=obs['rgbd_persisted_ns'];ids.add(obs['frame_uid'])
            for k in ('rgb','depth','support','capture_state'):
                assert file_digest(framespath.parent/obs[k+'_path'])[1]==obs[k+'_sha256']
            selected.append({k:r[k] for k in ('step','source_step','phase','robot_qpos','ctrl','arm_tracking_error_rad','actual_robot_target_contact','camera_world_pos_m','simulation_time_s')})
    assert len(ids)==len(frames)==len(frames_by_step)
    seal=run/'predictions/seal.json'
    vs=read(seal) if seal.is_file() else {}
    if vs:
        for file,h in vs['files'].items():assert file_digest(seal.parent/file)[1]==h
    trial=read(receipt) if receipt.is_file() else {}
    if n and 'mj_step' in trial:assert trial['mj_step']==n-1
    if trial.get('status')=='COMPLETED':
        assert len(frames)==10 and len(ids)==10 and vs['formal_completed']==vs['formal_model_forwards']==10
        assert phases and not errors and nsupport==n and not ncontact and finger_refs=={(-.025,.025)}
    s=read(ROOT/'raw/independent_settled/settling_result.json')
    assert s['steps']==128 and s['stable_window_step_start']==28 and s['stable_window_step_end']==128 and s['passed']
    audit=dict(physical_trace_rows=n,formal_integrations=max(0,n-1),worker_reported_integrations=trial.get('mj_step'),
        settling_integrations=s['steps'],joint_state_rows_at_exposures=selected,
        formal_attempts=int((run/'worker_dispatch_once.json').exists()),formal_status=trial.get('status'),formal_reason=trial.get('error') or trial.get('stop_reason'),
        new_physical_source_groups=int(bool(n)),formal_exposures=len(frames),
        exposures_by_pose=dict(Counter(r['pose'] for r in frames)),unique_frame_uid=len(ids),
        unique_rgb_files_by_content={s:len(set(r['rgb_sha256'] for r in frames if r['pose']==s)) for s in ('A','B')},
        support_active_rows=nsupport,robot_target_contact_rows=ncontact,guard_failures=errors,feedback_rows_by_phase=dict(phases),
        finger_references_m=sorted(finger_refs),first_sim_time_s=first['simulation_time_s'] if first else None,last_sim_time_s=last['simulation_time_s'] if last else None,
        formal_calls=vs.get('formal_calls_started'),formal_forwards=vs.get('formal_model_forwards'),historical_warmup_forwards=vs.get('warmup_model_forwards'),
        trace_sha256=file_digest(trace)[1] if trace.exists() else None,evidence_scope='physics, raw frames, ordered clocks and prediction seal verified; no inference, no dynamics')
    (ROOT/'results/physical_exposure_readback.json').write_text(json.dumps(audit,ensure_ascii=False,indent=2)+'\n')
    print({k:v for k,v in audit.items() if k!='joint_state_rows_at_exposures'})
if __name__=='__main__':verify()
