"""Bring an old AST-worker test fixture up to the actual parser defaults."""
import copy,json,sys
from pathlib import Path
W=Path('/home/zhuyupei/alicia_wa_full/.worktrees/protocol-v3-upgrade');sys.path.insert(0,str(W))
from simulation_validation.evidence import reference,write_new
from simulation_validation.isolation import _storage
C=Path('/home/zhuyupei/ssd_data/实验记录/Robot-Controller/maintenance/simulation_supplement_completion_20261109T041430Z')
B=W/'.runtime/simulation_resume_r1017'
old=C/'source_manifest_r1401.json';new=C/'source_manifest_r1403.json'
out=C/'worker_prefix_test_correction_r1403'
p=W/'simulation_validation/test_graph_ipc_wall_budget.py'
draft=B/'staging_prod_chain_r1384/test_worker_prefix_correction'
proposal=draft/'simulation_validation'/p.name
assert not out.exists() and not new.exists()
assert not json.loads((C/'checkpoint/PAUSED.json').read_bytes())['user_paused']
previous=json.loads(old.read_bytes())
assert all(reference(x)['sha256']==h for x,h in previous['canonical_source_sha256'].items())
raw=p.read_bytes();fixed=proposal.read_bytes()
assert raw.count(b"args=SimpleNamespace(run_id='fixture', closure_phase_qualification=True),")==1
assert fixed==raw.replace(b"args=SimpleNamespace(run_id='fixture', closure_phase_qualification=True),",b"args=SimpleNamespace(run_id='fixture', closure_phase_qualification=True, main_motion_speed_component=False),")
storage,binding=_storage(out,'ssd');out.mkdir();(out/'before').mkdir();(out/'proposal').mkdir()
(out/'before'/p.name).write_bytes(raw);(out/'proposal'/p.name).write_bytes(fixed)
source=copy.deepcopy(previous);h=reference(proposal)['sha256']
source['canonical_source_sha256'][str(p)]=h
if str(p) in source.get('retained_runtime_source_bindings',{}):source['retained_runtime_source_bindings'][str(p)]=h
write_new(new,source)
write_new(out/'criteria.json',dict(schema=1,previous_manifest=reference(old),source_manifest=reference(new),
    changed_sources=[str(p)],added_sources=[],before=reference(out/'before'/p.name),
    proposal=reference(out/'proposal'/p.name),failed_checks=reference(C/'production_loader_checks_r1402/results.json'),
    reason='AST worker-prefix fixture omitted existing parser default main_motion_speed_component=False',
    test_fixture_only=True,algorithm_sources_unchanged=True,physical_parameters_unchanged=True,
    stop_and_no_step_assertions_unchanged=True,storage_binding=binding,helper=reference(__file__)))
assert p.read_bytes()==raw;p.write_bytes(fixed)
assert all(reference(x)['sha256']==v for x,v in source['canonical_source_sha256'].items())
write_new(out/'application_receipt.json',dict(complete=True,criteria=reference(out/'criteria.json'),
    source_manifest=reference(new),applied=reference(p),hardware_connected=False,physical_steps=0))
storage.validate(out,expected=binding)
print(json.dumps(dict(source_manifest=str(new),test_sha256=h)))
