"""Preserve failed check evidence and apply one isolated-test mock correction."""
import copy
import json
from pathlib import Path
import sys
import time

W=Path('/home/zhuyupei/alicia_wa_full/.worktrees/protocol-v3-upgrade')
sys.path.insert(0,str(W))
from simulation_validation.evidence import reference,write_new
from simulation_validation.isolation import _storage
C=Path('/home/zhuyupei/ssd_data/实验记录/Robot-Controller/maintenance/simulation_supplement_completion_20261109T041430Z')
B=W/'.runtime/simulation_resume_r1017'
draft=B/'staging_prod_chain_r1384/loader_test_correction'
out=C/'production_loader_test_correction_r1398'
old=C/'source_manifest_r1387.json';new=C/'source_manifest_r1398.json'
target=W/'simulation_validation/test_production_candidate_loader.py'
proposal=draft/'simulation_validation'/target.name
assert not out.exists() and not new.exists()
assert not json.loads((C/'checkpoint/PAUSED.json').read_bytes())['user_paused']
previous=json.loads(old.read_bytes())
assert all(reference(p)['sha256']==h for p,h in previous['canonical_source_sha256'].items())
oldraw=target.read_bytes();newraw=proposal.read_bytes()
assert oldraw!=newraw
assert reference(target)['sha256']=='58520b86274086800c08e9b186a2e3b3e04697efcf8ad10388531bc167664115'
assert reference(proposal)['sha256']=='c094ee28a281f85124e92d44d09726209cde5ebfa2a41a5e7724359f28c293f5'
storage,binding=_storage(out,'ssd');out.mkdir();(out/'before').mkdir();(out/'proposal').mkdir()
(out/'before'/target.name).write_bytes(oldraw)
(out/'proposal'/target.name).write_bytes(newraw)
source=copy.deepcopy(previous)
source['canonical_source_sha256'][str(target)]=reference(proposal)['sha256']
if str(target) in source.get('retained_runtime_source_bindings',{}):
    source['retained_runtime_source_bindings'][str(target)]=reference(proposal)['sha256']
write_new(new,source)
write_new(out/'criteria.json',dict(schema=1,created_utc_ns=time.time_ns(),
    previous_manifest=reference(old),source_manifest=reference(new),
    parent_runtime_plan=reference(C/'production_loader_plan_r1386/criteria.json'),
    failed_checks=reference(C/'production_loader_checks_r1388/results.json'),
    changed_sources=[str(target)],added_sources=[],
    before=reference(out/'before'/target.name),proposal=reference(out/'proposal'/target.name),
    isolated_test_mock_only=True,algorithm_sources_unchanged=True,physical_parameters_unchanged=True,
    reason='namespace fault mock intercepted pathlib readlink; delegate every non-namespace path',
    storage_binding=binding,helper=reference(__file__)))
assert target.read_bytes()==oldraw;target.write_bytes(newraw)
assert all(reference(p)['sha256']==h for p,h in source['canonical_source_sha256'].items())
write_new(out/'application_receipt.json',dict(complete=True,criteria=reference(out/'criteria.json'),
    source_manifest=reference(new),applied=reference(target),production_modified=False,
    physical_steps=0,hardware_connected=False))
storage.validate(out,expected=binding)
print(json.dumps(dict(source_manifest=str(new),correction_plan=str(out/'criteria.json'))))
