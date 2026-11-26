"""One bounded kernel-isolated recorded-state dynamics diagnosis."""
import json
import sys
import time
from pathlib import Path

W=Path.cwd();sys.path.insert(0,str(W))
from simulation_validation.evidence import reference,checked_path,write_new
from simulation_validation.isolation import _storage,run_isolated
from simulation_validation.freeze import freeze
from simulation_validation.batch import resources

C=Path(Path('/tmp/simulation_current_campaign_path').read_text().strip())
plan=C/'finger_response_plan_r1259/criteria.json'
assert not json.loads((C/'checkpoint/PAUSED.json').read_bytes())['user_paused']
assert time.time()+90 < json.loads((C/'deadline_r1236/request.json').read_bytes())['deadline_epoch_sec']
old_path=C/'source_manifest_r1248.json';old=json.loads(old_path.read_bytes())
for p,h in old['canonical_source_sha256'].items():assert reference(p)['sha256']==h,p
new=freeze(checked_path(old['production_audit']))
retained={p:h for p,h in old['canonical_source_sha256'].items() if p not in new['canonical_source_sha256']}
new['canonical_source_sha256'].update(retained)
new['retained_runtime_source_bindings']=retained
added={str(W/'simulation_validation/finger_response_diagnostic.py')}
assert set(new['canonical_source_sha256'])-set(old['canonical_source_sha256'])==added
assert all(new['canonical_source_sha256'][p]==h for p,h in old['canonical_source_sha256'].items())
manifest=C/'source_manifest_r1260.json'
s,b=_storage(manifest,'ssd');write_new(manifest,new);s.validate(manifest,expected=b)
load=resources()
binding=dict(schema=1,criteria=reference(plan),source_manifest=reference(manifest),
    previous_source_manifest=reference(old_path),only_added_source=reference(W/'simulation_validation/finger_response_diagnostic.py'),
    launcher=reference(__file__),retained_prior_runtime_bindings=retained,resources=load,physical_owner='one isolated sequential diagnostic',
    cases_parallel=False,cpu_affinity=[4],diagnostic_wall_limit_sec=60,outer_wall_limit_sec=75,
    outer_sealing_reserve_sec=15,hardware_connected=False,complete_task_trials=0,
    simulation_phase_success=None,production_source_unchanged=True)
write_new(plan.parent/'execution_binding.json',binding)
result=run_isolated(C/'finger_response_r1261',manifest,
    ['-m','simulation_validation.finger_response_diagnostic','--criteria',str(plan)],
    backend='ssd',cpus=[4],timeout_sec=75)
print(json.dumps(result,ensure_ascii=False))
