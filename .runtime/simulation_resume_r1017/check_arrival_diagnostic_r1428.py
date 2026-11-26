"""Freeze and execute one diagnostic-only ordinary source-pair comparison."""
import copy,json,sys,time,xml.etree.ElementTree as ET
from pathlib import Path
W=Path('/home/zhuyupei/alicia_wa_full/.worktrees/protocol-v3-upgrade');sys.path.insert(0,str(W))
from simulation_validation.evidence import reference,write_new
from simulation_validation.isolation import _storage,run_isolated
C=Path('/home/zhuyupei/ssd_data/实验记录/Robot-Controller/maintenance/simulation_supplement_completion_20261109T041430Z')
B=W/'.runtime/simulation_resume_r1017';root=B/'arrival_diagnostic_candidate_r1427'
out=C/'arrival_diagnostic_checks_r1428';manifest=C/'source_manifest_r1429.json'
assert not out.exists() and not manifest.exists()
control=json.loads((C/'checkpoint/PAUSED.json').read_bytes());assert not control['user_paused']
assert control['resume']==reference(C/'resume_r1422/authorization.json')
previous=C/'source_manifest_r1403.json';source=json.loads(previous.read_bytes())
assert all(reference(p)['sha256']==h for p,h in source['canonical_source_sha256'].items())
original=W/'src/alicia_grasp_modes/src/alicia_grasp_modes/arrival_dense_identity.py'
assert reference(original)['sha256']==reference(root/'previous/arrival_dense_identity.py')['sha256']
candidate=root/'src/alicia_grasp_modes/src/alicia_grasp_modes/arrival_dense_identity.py'
assert candidate.read_bytes().replace(b"        if proposal is None:\n            return finish(False, 'HOMOGRAPHY_PROPOSAL_UNAVAILABLE')\n",b'')==original.read_bytes()
source=copy.deepcopy(source)
files=[*sorted(root.rglob('*.py')),B/'run_arrival_diagnostic_tests_r1428.py']
extra={str(p):reference(p)['sha256'] for p in files}
source['canonical_source_sha256'].update(extra);source['retained_runtime_source_bindings'].update(extra)
write_new(manifest,source)
storage,binding=_storage(out,'ssd');out.mkdir()
write_new(out/'criteria.json',dict(schema=1,user_resume=control['resume'],source_manifest=reference(manifest),
    previous_manifest=reference(previous),candidate_source=reference(candidate),original_source=reference(original),
    archived_original=reference(root/'previous/arrival_dense_identity.py'),test=reference(root/'tests/test_arrival_missing_proposal_diagnostic.py'),
    consumer_audit=reference(root/'consumer_audit.json'),expected_cases=20,collect_before_execution=True,
    comparison='same constructed pixels: only missing-proposal code changes; all acceptances, other fields, deadlines, inputs and clock-call counts identical',
    recorded_23_frames_replayed=False,production_applied=False,world_task_started=False,
    physics_steps=0,hardware_connected=False,cpus=[8,9],outer_per_entry_sec=120.,storage_binding=binding,helper=reference(__file__)))
began=time.monotonic();runner=str(B/'run_arrival_diagnostic_tests_r1428.py')
col=run_isolated(out/'collect',manifest,[runner,'--collect-only'],cpus=[8,9],timeout_sec=120.)
inv=json.loads((out/'collect/test_inventory.json').read_bytes());ids=inv['collected_case_ids']
write_new(out/'collected_cases.json',dict(case_ids=ids,count=len(ids)))
assert col['passed'] and inv['exitstatus']==0 and len(ids)==len(set(ids))==20
iso=run_isolated(out/'run',manifest,[runner],cpus=[8,9],timeout_sec=120.)
runinv=json.loads((out/'run/test_inventory.json').read_bytes());tree=ET.parse(out/'run/junit.xml')
cases=list(tree.iter('testcase'));bad=list(tree.iter('failure'))+list(tree.iter('error'))+list(tree.iter('skipped'))
expected=['.'.join(n.split('::')[0][:-3].split('/'))+'::'+n.split('::')[-1] for n in ids]
actual=[n.get('classname','')+'::'+n.get('name','') for n in cases]
passed=bool(iso['passed'] and runinv['exitstatus']==0 and runinv['collected_case_ids']==ids
    and len(cases)==20 and not bad and sorted(actual)==sorted(expected))
write_new(out/'results.json',dict(schema=1,all_passed=passed,source_manifest=reference(manifest),
    criteria=reference(out/'criteria.json'),collect_isolation=reference(out/'collect/isolation_result.json'),
    run_isolation=reference(out/'run/isolation_result.json'),junit=reference(out/'run/junit.xml'),
    collected_cases=reference(out/'collected_cases.json'),collected=20,executed=len(cases),
    failures=len(list(tree.iter('failure'))),errors=len(list(tree.iter('error'))),skipped=len(list(tree.iter('skipped'))),
    exact_collected_test_coverage=runinv['collected_case_ids']==ids and sorted(actual)==sorted(expected),
    wall_sec=time.monotonic()-began,production_applied=False,recorded_case07_reproduced=False,
    hardware_connected=False,physics_steps=0,full_task_success_claimed=False))
storage.validate(out,expected=binding)
print(json.dumps(dict(all_passed=passed,cases=len(cases),bad=len(bad),output=str(out)),ensure_ascii=False))
if not passed:raise SystemExit(2)
