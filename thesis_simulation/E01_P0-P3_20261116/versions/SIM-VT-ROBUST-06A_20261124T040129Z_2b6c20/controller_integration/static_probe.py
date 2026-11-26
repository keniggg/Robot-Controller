"""Run the sealed 06-PREP native isolation/readback and extend it with step-zero derivative telemetry."""
import hashlib,json,os,runpy,sys,time
from pathlib import Path
HERE=Path(__file__).resolve().parents[1]
P=HERE.parent/'SIM-VT-ROBUST-06-PREP_20261124T033231Z_7b6315'
z=runpy.run_path(str(P/'source/private_probe.py'))
mj,model,data,out=z['mj'],z['model'],z['a'],z['OUT']
sys.path[:0]=[str(HERE/'controller_integration'),str(HERE/'measurement')]
from native_port import SimulationSink,GuardFailure,Port
from boundary import Boundary
from native_sample import NativeJournal
from frozen import digest
from stop_owner_adapter import ReferenceSchedule
from stop_owner import Clock,EightAxisOwner
ref=data.ctrl.copy()
sc=ReferenceSchedule([ref])
ids=dict(model_hash=digest(P/'models/stop_bench/model.xml'),scene_hash=digest(P/'models/stop_bench/scene_contract.json'),source_state_hash=z['before'],path_hash=sc.path_hash,trial_id='static_zero06a')
def clock():return Clock(0,0,time.monotonic_ns())
owner=EightAxisOwner(ids,sc,clock(),policy=None,authorization={'scope':'software_dry_run','trial_id':ids['trial_id'],'path_hash':sc.path_hash})
sink=SimulationSink(mj,model,data,ids)
denied=None
try:sink.check('native',0)
except GuardFailure as ex:denied=str(ex)
assert denied
j=NativeJournal(mj,model,ids,out/'native_sample')
sample=j.sample(data,clock(),owner.events[-1],forward_dynamics=True)
domain=json.loads((HERE/'local_safe_domain/local_safe_domain.json').read_bytes())
gate_ids=dict(ids,trial_id='static-native-entry06a')
gate_sink=SimulationSink(mj,model,z['b'],gate_ids)
gate_owner=EightAxisOwner(gate_ids,sc,clock(),policy=None,authorization={'scope':'software_dry_run','trial_id':gate_ids['trial_id'],'path_hash':sc.path_hash})
port=Port(gate_owner,gate_sink,gate_ids,dict(lo=domain['lower'],hi=domain['upper'],feedback_age_ns=50000000000,
        clearance_floor_m=None,roster_sha256=j.clear.roster.sha256,stop_excursion_lo=None,stop_excursion_hi=None,
        stop_and_hold_max_steps=None),clock(),scope='native')
# A cold geometry readback is not a certified operating reference. Actual native execution entry
# checks the admission capability before any measurement, target write, or step.
gate_journal=NativeJournal(mj,model,gate_ids,out/'closed_gate_journal')
runner=Boundary(port,gate_sink,gate_owner,gate_journal,z['b'],out)
missing_owner_denials=[]
for action in (lambda:gate_sink.emit(gate_sink.echo(),0),lambda:gate_sink._physics_step_at_authorized_boundary(0)):
    try:action()
    except GuardFailure as exc:missing_owner_denials.append(str(exc))
    else:raise AssertionError('owner-less operation could proceed')
assert missing_owner_denials==['missing_control_owner_capability']*2
try:
    runner.once()
except GuardFailure as e:
    assert str(e)=='no_native_permission'
else:raise AssertionError('native gate did not block')
assert port.reason=='no_native_permission' and runner.closed
runner.log.close();gate_journal.close()
owner.observe(clock(),ids,q=sample['q_actual8'],dq=sample['dq_actual8'],reference_echo=sample['ctrl8'])
j.ingest(owner.events,sample)
owner.request_stop('static-stop','all',clock(),ids);owner.accept_stop('static-stop',clock(),ids)
j.ingest(owner.events,sample);j.close()
assert z['before']==z['value_hash'](z['state'](data)) and sink.native_commits==0 and data.time==0
assert all(sample[k] is not None for k in ['qdd8','actuator_force8','generalized_actuator_force8']) and sample['all_85_pairs_status']=='COMPLETE'
(out/'result.json').write_text(json.dumps(dict(status='PASS',source='fresh independent MjData cold zero state; not motion initial state',trial_id=ids['trial_id'],source_state_sha256=ids['source_state_hash'],full_state_after_sha256=z['value_hash'](z['state'](data)),compiled_mujoco=mj.__version__,points=1,physics_steps=0,ros=0,hardware=0,ctrl_writes=0,native_commits=0,required_pairs=85,observed_pairs=sample['clearance']['count'],denial=denied,native_entry_guard_reason=port.reason,unowned_write_and_step_denials=missing_owner_denials,compiled_mjb_sha256=sink.compiled_hash,private_independent_data_blocks=2,stop_achieved=None,sample_file='native_sample/boundary.jsonl'),indent=2))
