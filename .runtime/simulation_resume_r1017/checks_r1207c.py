import json,sys,time,xml.etree.ElementTree as ET
from pathlib import Path
W=Path.cwd();sys.path.insert(0,str(W))
from simulation_validation.evidence import reference,write_new
from simulation_validation.freeze import freeze
from simulation_validation.isolation import _storage,run_isolated
C=Path(Path('/tmp/simulation_current_campaign_path').read_text().strip());out=C/'arm_write_barrier_checks_r1207c';manifest=C/'source_manifest_r1207c.json'
base_ref=reference(C/'arm_write_barrier_checks_r1207/results.json');base=json.loads(Path(base_ref['path']).read_bytes());assert base['all_passed'] and base['total_cases']==297
prior_ref=reference(C/'arm_write_barrier_checks_r1207b/results.json');prior=json.loads(Path(prior_ref['path']).read_bytes());assert prior['all_passed'] is False and len(prior['unexpected'])==3
old=json.loads((C/'source_manifest_r1207b.json').read_bytes());m=freeze(C/'source_audit_r612.json')
for item in old.get('additional_executable_bindings',[]):
 assert reference(item['path'])['sha256']==item['sha256'];m['canonical_source_sha256'][item['path']]=item['sha256']
m['additional_executable_bindings']=old.get('additional_executable_bindings',[])
test_path=str(W/'simulation_validation/test_arm_write_barrier_additional.py')
assert set(m['canonical_source_sha256'])==set(old['canonical_source_sha256'])
assert {p for p,h in old['canonical_source_sha256'].items() if m['canonical_source_sha256'][p]!=h}=={test_path}
assert old['canonical_source_sha256'][test_path]=='aca1aabcbc559531c455bcfb953682d46e3321facda3438c4e0fb54dc4f73939'
assert reference(test_path)['sha256']=='5797603c7642dfba5071e32455522f0d682f5def545e0371e497d966af6cd20e'
s,b=_storage(out,'ssd');out.mkdir();write_new(manifest,m)
names=[row['name'] for row in prior['unexpected']]
args=['-q','-p','no:cacheprovider','--junitxml='+str(out/'tests/junit.xml'),'--basetemp='+str(out/'tests/testdata')]+['simulation_validation/test_arm_write_barrier_additional.py::'+name for name in names]
write_new(out/'criteria.json',dict(source_manifest=reference(manifest),previous=prior_ref,only_changed_source=test_path,runtime_unchanged=True,rerun_test_ids=names,retained_case_count=302,repair='test tuple assignment; use exact existing message timestamp instead of a reconstructed integer; no timestamp changes',storage_binding=b))
code="import os,sys;os.environ['MUJOCO_GL']='disable';sys.path.insert(0,'.runtime/mujoco-3.2.3');sys.path.insert(0,'src/alicia_flexible_grasp_supervisor/tests');import pytest;raise SystemExit(pytest.main("+repr(args)+'))'
began=time.monotonic();iso=run_isolated(out/'tests',manifest,['-c',code],cpus=[8,9],timeout_sec=120)
fresh=list(ET.parse(out/'tests/junit.xml').getroot().iter('testcase')) if (out/'tests/junit.xml').exists() else []
previous=list(ET.parse(C/'arm_write_barrier_checks_r1207b/tests/junit.xml').getroot().iter('testcase'))
retained=[c for c in previous if not any(x.tag in ('failure','error','skipped') for x in c)]
combined=retained+fresh;assert len(retained)==5 and sorted(c.get('name') for c in fresh)==sorted(names)
ids=[c.get('classname','')+'::'+c.get('name','') for c in combined];assert len(ids)==len(set(ids))==8 and set(ids)==set(prior['new_test_ids'])
bad=[c.attrib for c in combined if any(x.tag in ('failure','error','skipped') for x in c)]
result=dict(all_passed=bool(iso['passed'] and not bad),total_cases=305,new_cases=8,rerun_cases=3,retained_cases=297,retained_additional_cases=5,retained_results=base_ref,previous_additional_results=prior_ref,source_manifest=reference(manifest),runtime_unchanged=True,exact_test_ids_no_duplicates=True,new_test_ids=ids,unexpected=bad,isolation=iso,wall_sec=time.monotonic()-began,changed_sources=prior['changed_sources'],added_sources=prior['added_sources'],physical_steps=0,full_task_success=False,lift_tested=False)
write_new(out/'results.json',result);s.validate(out,expected=b);print(json.dumps(dict(all_passed=result['all_passed'],total_cases=305,rerun_cases=3,unexpected=bad)));raise SystemExit(0 if result['all_passed'] else 2)
