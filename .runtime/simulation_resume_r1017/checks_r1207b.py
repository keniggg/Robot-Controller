import json,sys,time,xml.etree.ElementTree as ET
from pathlib import Path
W=Path.cwd();sys.path.insert(0,str(W))
from simulation_validation.evidence import reference,write_new
from simulation_validation.freeze import freeze
from simulation_validation.isolation import _storage,run_isolated
from simulation_validation.batch import resources
C=Path(Path('/tmp/simulation_current_campaign_path').read_text().strip());out=C/'arm_write_barrier_checks_r1207b';manifest=C/'source_manifest_r1207b.json'
prior_ref=reference(C/'arm_write_barrier_checks_r1207/results.json');prior=json.loads(Path(prior_ref['path']).read_bytes());assert prior['all_passed'] and prior['total_cases']==297
old_ref=reference(C/'source_manifest_r1207.json');old=json.loads(Path(old_ref['path']).read_bytes());m=freeze(C/'source_audit_r612.json')
for item in old.get('additional_executable_bindings',[]):
 assert reference(item['path'])['sha256']==item['sha256'];m['canonical_source_sha256'][item['path']]=item['sha256']
m['additional_executable_bindings']=old.get('additional_executable_bindings',[])
new_test=str(W/'simulation_validation/test_arm_write_barrier_additional.py')
assert set(m['canonical_source_sha256'])-set(old['canonical_source_sha256'])=={new_test}
assert all(m['canonical_source_sha256'].get(p)==h for p,h in old['canonical_source_sha256'].items())
s,b=_storage(out,'ssd');out.mkdir();write_new(manifest,m)
r=resources();assert r['memory']['MemAvailable']>4*1024**3
write_new(out/'criteria.json',dict(source_manifest=reference(manifest),previous=prior_ref,previous_manifest=old_ref,runtime_unchanged=True,only_added_source=new_test,workers=1,reason='one additional finite boundary fixture file',cpus=[8,9],resources=r,storage_binding=b))
args=['-q','-p','no:cacheprovider','--junitxml='+str(out/'tests/junit.xml'),'--basetemp='+str(out/'tests/testdata'),'simulation_validation/test_arm_write_barrier_additional.py']
code="import os,sys;os.environ['MUJOCO_GL']='disable';sys.path.insert(0,'.runtime/mujoco-3.2.3');sys.path.insert(0,'src/alicia_flexible_grasp_supervisor/tests');import pytest;raise SystemExit(pytest.main("+repr(args)+'))'
began=time.monotonic();iso=run_isolated(out/'tests',manifest,['-c',code],cpus=[8,9],timeout_sec=240)
cases=list(ET.parse(out/'tests/junit.xml').getroot().iter('testcase')) if (out/'tests/junit.xml').exists() else []
bad=[c.attrib for c in cases if any(x.tag in ('failure','error','skipped') for x in c)]
ids=[c.get('classname','')+'::'+c.get('name','') for c in cases]
old_ids=[i for row in prior['rows'] for i in row['test_ids']];assert len(old_ids)==len(set(old_ids)) and not set(ids)&set(old_ids)
result=dict(all_passed=bool(iso['passed'] and cases and not bad),total_cases=len(old_ids)+len(ids),new_cases=len(ids),retained_cases=len(old_ids),retained_results=prior_ref,source_manifest=reference(manifest),runtime_unchanged=True,exact_test_ids_no_duplicates=True,new_test_ids=ids,unexpected=bad,isolation=iso,wall_sec=time.monotonic()-began,changed_sources=prior['changed_sources'],added_sources=prior['added_sources']+[new_test],physical_steps=0,full_task_success=False,lift_tested=False)
write_new(out/'results.json',result);s.validate(out,expected=b);print(json.dumps(result));raise SystemExit(0 if result['all_passed'] else 2)
