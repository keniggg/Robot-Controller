"""Launch a guarded zero-motion check, then consume exactly one source-specific dispatch authorization."""
import argparse, hashlib,json,os,subprocess,sys,time
from pathlib import Path
D=Path(__file__).resolve().parents[1]
P=D.parent/'SIM-VT-M3-REAPPEAR-01_20261122T055733Z_d27877'
O=D.parent/'SIM-VT-OBSPOSE-01_20261122T082246Z_bcd240'
DI=D.parent/'SIM-VT-DETECTOR-DIAG-01_20261122T073507Z_f57910'
WORK=D/'source_snapshot/native_platform'
S=D/'source_snapshot'
def read(p):return json.loads(p.read_bytes())
def sha(p):
    h=hashlib.sha256()
    with p.open('rb') as f:
        for b in iter(lambda:f.read(1<<20),b''):h.update(b)
    return h.hexdigest()
def ref(p): return dict(path=str(p.resolve(strict=True)),sha256=sha(p))
def save(p,obj):
    with p.open('x',encoding='utf8') as f:
        json.dump(obj,f,indent=2,ensure_ascii=False,allow_nan=False);f.write('\n');f.flush();os.fsync(f.fileno())
def main():
    ap=argparse.ArgumentParser();ap.add_argument('out');ap.add_argument('--preflight');opt=ap.parse_args()
    name=opt.out
    formal=name=='formal_001'
    assert formal or (name.startswith('preflight_') and name[10:].isdigit())
    output=D/'raw/physics'/name
    assert not output.exists()
    group=read(D/'audit/init/independent_camera_settled/observed_start.json')['source_group_id']
    run=D.name+'_formal_001'
    n=D/'plans/native_reference_admission.json'
    base=D/'raw/independent_settled'
    provenance=read(n);geometry=D/'results/formal_geometric_admission.json'
    geo=read(geometry)
    assert provenance['passed'] and provenance['full_fcl_dense_and_continuous_qualified'] and geo['passed'] and geo['source_group_id']==group
    files=dict(source=D/'audit/init/independent_camera_settled/observed_start.json',settling=base/'settling_result.json',
        restored=D/'audit/init/independent_camera_settled/readback.json',settled_snapshot=base/'physically_settled_initial_state.json',
        policy=D/'configs/independent_init_settling_policy.json',geometry=P/'evidence/geometry_envelope.json',
        fixture=D/'audit/init/independent_fixture_rebind/configs/fixed_fixture_contract.json',
        settle_receipt=base/'characterization_preflight.json',nominal=P/'evidence/historical_nominal_carton_pose.json',
        model=P/'models/frozen_scene/model.xml',actual_settled_model=base/'scene/model.xml',selected=geometry,geometric=geometry,
        native=n, native_full=Path(provenance['full_fcl_coverage']['path']),native_iso=Path(provenance['isolation']['path']),
        packet=D/'plans/native_formal_reference.npz',reference_spec=D/'plans/native_formal_reference.json',physical=D/'configs/formal_dynamics_scope.json',
        binding=D/'audit/worker_binding.json',processor=S/'formal_observation.py')
    assert provenance['measured_source_sha256']==sha(files['source']) and provenance['native_reference_npz']==ref(files['packet'])
    assert provenance['full_fcl_coverage']==ref(files['native_full']) and provenance['isolation']==ref(files['native_iso'])
    full=read(files['native_full']);spec=read(files['reference_spec'])
    assert full['passed'] and read(files['native_iso'])['passed'] and full['rows']==spec['steps']+1 and spec['source_group_id']==group
    assert spec['dt_s']==.002 and spec['steps']==35664 and read(files['source'])['model_sha256']==sha(files['model'])==sha(files['actual_settled_model'])
    token=dict(run_id=run,source_group_id=group,packet_sha256=sha(files['packet']),source_sha256=sha(files['source']),dispatch_budget=1,retry=False)
    if formal:
        assert opt.preflight and opt.preflight.startswith('preflight_') and opt.preflight[10:].isdigit()
        pre=D/'raw/physics'/opt.preflight
        files.update(preflight_pass=pre/'preflight.json',preflight_isolation=pre/'isolation_result.json')
        assert read(files['preflight_pass'])['status']=='PASS' and read(files['preflight_isolation'])['passed']
        old=read(D/'plans'/('contract_'+opt.preflight+'.json'))
        assert all(old['files'][k]==ref(v) for k,v in files.items() if not k.startswith('preflight'))
        # Claim before launch. A failed or interrupted attempt permanently burns the ticket.
        tokenfile=D/'audit/formal_dispatch_once.json'
        save(tokenfile,dict(token,monotonic_claim_ns=time.monotonic_ns(),preflight_sha256=sha(files['preflight_pass'])))
        files['token']=tokenfile
    cfg=D/'plans'/('contract_'+name+'.json')
    save(cfg,dict(source_group_id=group,run_id=run,files={k:ref(v) for k,v in files.items()},
                  exact_packet_rows=full['rows'],packet_sha256=sha(files['packet']),synchronization='LOCKSTEP_PHYSICS_WAIT',
                  max_formal_trials=1 if formal else 0,step_limit=spec['steps'] if formal else 0))
    sources=read(P/'audit/contact_attempt_001_source_manifest.json')['canonical_source_sha256'].copy()
    leaves=list(files.values())+[cfg,S/'obspose_bootstrap.py',S/'obspose_dispatch.py',S/'obspose_worker.py',
        S/'wrist_capture.py',S/'formal_observation.py',Path(__file__),O/'source_snapshot/detector_formal_batch.py',
        DI/'source_snapshot/detector_frozen_roi_trace.py',DI/'source_snapshot/detector_diagnostic.py']
    leaves.extend(p for p in WORK.rglob('*') if p.is_file())
    for p in leaves:
        key=str(p.resolve(strict=True));val=sha(p)
        assert key not in sources or sources[key]==val,key
        sources[key]=val
    manifest=D/'plans'/('manifest_'+name+'.json')
    save(manifest,dict(canonical_source_sha256=sources))
    cpus=sorted(os.sched_getaffinity(0))[:4]
    env={**os.environ,'PYTHONDONTWRITEBYTECODE':'1'};env.pop('PYTHONPATH',None)
    argv=['--output',str(output),'--source-manifest',str(manifest),'--storage-backend','ssd','--cpus',','.join(map(str,cpus)),'--timeout-sec','600','--',str(S/'obspose_bootstrap.py')]
    for phase in ('plan','run'):
        cmd=['/usr/bin/python3','-B','-m','simulation_validation.isolation',phase]+argv
        with (D/'plans'/('isolation_'+name+'_'+phase+'.log')).open('xb') as f:
            code=subprocess.run(cmd,cwd=WORK,env=env,stdout=f,stderr=subprocess.STDOUT,timeout=650).returncode
        if code:raise SystemExit(code)
if __name__=='__main__':main()
