"""Exercise owner -> telemetry against one fresh native sample; zero control writes."""
import runpy, sys, time
from pathlib import Path
z=runpy.run_path(str(Path(__file__).resolve().with_name('private_probe.py')))
globals().update({k:z[k] for k in ('ROOT','OUT','model','a','b','mj','np','sha','value_hash','state','before','report')})
sys.path.insert(0,str(ROOT/'source'))
from stop_owner import Clock, EightAxisOwner
from stop_owner_adapter import ReferenceSchedule
from bench_clearance import BenchClearance
from measurement import Recorder
from measurement_geometry import ModelGeometry
import json
contract=ROOT/'models/stop_bench/scene_contract.json'
ref=[float(x) for x in a.ctrl]
schedule=ReferenceSchedule([ref])
ids=dict(model_hash=report['model_sha256'],scene_hash=sha(contract),path_hash=schedule.path_hash,
         source_state_hash=before,trial_id='static-reference-readback-no-physical-trial')
sim_domain='bench.private.mjData.time'
wall_domain='linux.monotonic_ns.one_process'
def clock():
    return Clock(0,round(float(a.time)*1e9),time.monotonic_ns())
geo=ModelGeometry(mj,model,ids['model_hash'],ids['scene_hash'])
clearance_provider=BenchClearance(mj,model,OUT)
current_clearance,pair_evidence=clearance_provider.read(a,0)
assert current_clearance['full_coverage'] and current_clearance['count']==85
(OUT/'pairs.json').write_text(json.dumps(pair_evidence,indent=2))
clearance_provider.close()
observations=Recorder(ids,sim_domain,wall_domain,surface=geo.surface,clearance_set_hash=clearance_provider.roster.sha256,evidence_kind='single native static readback and in-process software STOP; no actuator or motion')
owner=EightAxisOwner(ids,schedule,clock(),policy=None,authorization={'scope':'software_dry_run','trial_id':ids['trial_id'],'path_hash':schedule.path_hash})
token=owner.lease()
owner.request_stop('readback-only','all',clock(),ids)
owner.accept_stop('readback-only',clock(),ids)
stale=owner.advance(token,clock(),ids)
assert stale['event']=='stale_reference' and stale['stop_latched']
q=[i['q'] for i in report['axes']]
v=[i['dq'] for i in report['axes']]
owner.observe(clock(),ids,q=q,dq=v,reference_echo=tuple(float(e) for e in a.ctrl))
for event in owner.events:
    observations.ingest_owner(event,geometry=geo.read(a,0,clearance=current_clearance) if event['event']=='feedback' else None)
assert len(observations.samples)==1 and observations.samples[0]['q_actual8']==q
assert observations.samples[0]['geometry']['q8_sha256']==geo.read(a,0)['q8_sha256']
observations.write(OUT/'measured')
summary=observations.summarize()['stops'][0]
assert 'all_settled' not in summary['event_stamps'] and summary['intervals']['freeze_to_all_settled']['status']=='UNKNOWN'
assert value_hash(state(a))==value_hash(state(b))==before and a.time==0 and len(ref)==8
assert np.array_equal(a.ctrl,ref)
with (OUT/'owner_events.jsonl').open('x') as f:
    for event in owner.events:
        f.write(json.dumps(event)+'\n')
(OUT/'pipeline.json').write_text(json.dumps(dict(result='PASS',identities=ids,scene_contract=str(contract),
    sample_count=1,checked_pairs=current_clearance['count'],minimum_clearance_m=current_clearance['minimum_m'],closest_pair=current_clearance['pair'],independent_native_states=2,control_echo_origin='fresh MjData.ctrl, read only',
    wall_clock=wall_domain,sim_clock=sim_domain,sim_step=0,sim_time_s=0,actual_carton_route_loaded=False,
    stale_writer_denied=True,source_state_integration_sha256=before,final_state_integration_sha256=value_hash(state(a)),
    all_settled_claimed=False,braking_distance=None,metrics='measured/metrics.json',observed_owner_events=[x['event'] for x in owner.events],
    integrated_physics_steps=0,dispatched_references=0),indent=2))
