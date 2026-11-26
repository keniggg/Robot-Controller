"""Freeze and run exactly twelve isolated observer component contracts once."""
import ast
import copy
import json
from pathlib import Path
import sys
import time
import xml.etree.ElementTree as ET

W=Path('/home/zhuyupei/alicia_wa_full/.worktrees/protocol-v3-upgrade');sys.path.insert(0,str(W))
from simulation_validation.evidence import reference,write_new
from simulation_validation.isolation import _storage,run_isolated
C=Path('/home/zhuyupei/ssd_data/实验记录/Robot-Controller/maintenance/simulation_supplement_completion_20261109T041430Z')
B=W/'.runtime/simulation_resume_r1017';draft=B/'staging_resume_r1422/arrival_proposal'
root=B/'arrival_capture_component_r1439';out=C/'arrival_capture_checks_r1440'
previous=C/'source_manifest_r1424.json';manifest=C/'source_manifest_r1439.json'
runner=B/'run_arrival_capture_tests_r1439.py'
assert not root.exists() and not out.exists() and not manifest.exists()
control=json.loads((C/'checkpoint/PAUSED.json').read_bytes());assert not control['user_paused']
assert control['resume']==reference(C/'resume_r1422/authorization.json')
source=json.loads(previous.read_bytes())
assert all(reference(p)['sha256']==h for p,h in source['canonical_source_sha256'].items())
expected={'arrival_input_capture.py':'4eef245bd979be7dc2700a2ddf551791470aab72a683e4ac4709b23858a0d5c1',
    'test_arrival_input_capture.py':'239ed527108b46e3fecc7b3dbb17f9b7bf69c4e7111990f245309fb842a449b0'}
for n,h in expected.items():assert reference(draft/n)['sha256']==h
root.mkdir();(root/'tests').mkdir()
for n in expected:
    p=root/n if n=='arrival_input_capture.py' else root/'tests'/n
    p.write_bytes((draft/n).read_bytes());assert reference(p)['sha256']==expected[n]
for n in ['PREPARATION.json','CAPTURE_PLAN.json','README.md']:(root/n).write_bytes((draft/n).read_bytes())
files=[root/'arrival_input_capture.py',root/'tests/test_arrival_input_capture.py',runner]
source=copy.deepcopy(source);extra={str(p):reference(p)['sha256'] for p in files}
source['canonical_source_sha256'].update(extra);source['retained_runtime_source_bindings'].update(extra)
storage,binding=_storage(out,'ssd');out.mkdir();write_new(manifest,source)
write_new(out/'criteria.json',dict(schema=1,user_resume=control['resume'],source_manifest=reference(manifest),
    previous_manifest=reference(previous),frozen_sources=[reference(p) for p in files],draft_sources=expected,
    preparation=reference(root/'PREPARATION.json'),capture_plan=reference(root/'CAPTURE_PLAN.json'),
    expected_cases=12,collect_before_execution=True,cpus=[4,5],outer_entry_timeout_sec=120.,
    comparison='constructed observer contracts: actual original calls, aliases, return/exception identity, lazy refs and bounded durable recording',
    production_source_applied=False,current_simulation_wiring_applied=False,world_task_started=False,
    physics_steps=0,hardware_connected=False,case07_pixels_replayed=False,automatic_retry=False,
    storage_binding=binding,helper=reference(__file__)))
began=time.monotonic();result=dict(schema=1,all_passed=False,source_manifest=reference(manifest),
    criteria=reference(out/'criteria.json'),previous_manifest=reference(previous),collected=0,executed=0,
    failures=0,errors=0,skipped=0,exact_collected_test_coverage=False,physical_steps=0,
    hardware_connected=False,source_or_deployment_applied=False,world_task_started=False,
    case07_reproduced=False,full_task_success_claimed=False)
try:
    col=run_isolated(out/'collect',manifest,[str(runner),'--collect-only'],cpus=[4,5],timeout_sec=120.)
    result['collect_isolation']=reference(out/'collect/isolation_result.json')
    inventory=json.loads((out/'collect/test_inventory.json').read_bytes())
    ids=inventory['collected_case_ids'];expected_junit=inventory['expected_junit_ids']
    result['collected']=len(ids)
    result['collected_cases']=write_new(out/'collected_cases.json',dict(case_ids=ids,expected_junit_ids=expected_junit,
        count=len(ids),actual_collection_inventory=reference(out/'collect/test_inventory.json')))
    assert col['passed'] and inventory['exitstatus']==0 and len(ids)==len(set(ids))==12
    iso=run_isolated(out/'run',manifest,[str(runner)],cpus=[4,5],timeout_sec=120.)
    result['run_isolation']=reference(out/'run/isolation_result.json')
    runinv=json.loads((out/'run/test_inventory.json').read_bytes());tree=ET.parse(out/'run/junit.xml')
    cases=list(tree.iter('testcase'));actual=[x.get('classname','')+'::'+x.get('name','') for x in cases]
    count={kind:len(list(tree.iter(tag))) for kind,tag in [('failures','failure'),('errors','error'),('skipped','skipped')]}
    result.update(executed=len(cases),**count,junit=reference(out/'run/junit.xml'),
        run_inventory=reference(out/'run/test_inventory.json'),actual_junit_ids=actual,
        exact_collected_test_coverage=runinv['collected_case_ids']==ids and sorted(actual)==sorted(expected_junit))
    result['all_passed']=bool(iso['passed'] and runinv['exitstatus']==0 and result['exact_collected_test_coverage']
        and len(cases)==12 and all(v==0 for v in count.values()))
except BaseException as exc:result['host_error']=dict(type=type(exc).__name__,message=str(exc))
result['wall_sec']=time.monotonic()-began;write_new(out/'results.json',result)
storage.validate(out,expected=binding)
print(json.dumps(dict(output=str(out),**{k:result[k] for k in ['all_passed','collected','executed','failures','errors','skipped','exact_collected_test_coverage','wall_sec']},host_error=result.get('host_error')),ensure_ascii=False))
if not result['all_passed']:raise SystemExit(2)
