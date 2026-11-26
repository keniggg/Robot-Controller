import concurrent.futures,json,sys,time,xml.etree.ElementTree as ET
from pathlib import Path
W=Path.cwd();sys.path.insert(0,str(W))
from simulation_validation.evidence import reference,write_new,checked_path
from simulation_validation.freeze import freeze
from simulation_validation.isolation import _storage,run_isolated
from simulation_validation.batch import resources
from simulation_validation.simulation_parameter_record import build_main_arm_speed_record
C=Path(Path('/tmp/simulation_current_campaign_path').read_text().strip())
old=C/'logic_speed_checks_r1163';prior=json.loads((old/'results.json').read_bytes());criteria=json.loads((old/'criteria.json').read_bytes())
assert {r['group'] for r in prior['rows'] if not r['passed']}=={0,6}
oldmanifest=json.loads((C/'source_manifest_r1163.json').read_bytes());new=freeze(C/'source_audit_r612.json')
changed=[p for p,h in oldmanifest['canonical_source_sha256'].items() if reference(p)['sha256']!=h]
assert {Path(p).name for p in changed}=={'test_contact_tolerance_native_replay.py'},changed
for item in oldmanifest.get('additional_executable_bindings',[]):
 assert reference(item['path'])['sha256']==item['sha256'];new['canonical_source_sha256'][item['path']]=item['sha256']
new['additional_executable_bindings']=oldmanifest.get('additional_executable_bindings',[])
manifest=C/'source_manifest_r1165.json';write_new(manifest,new)
history=C/'render_states_r874/historical_inputs.json';assert len(json.loads(history.read_bytes())['captures'])==120
out=C/'logic_speed_checks_r1165';s,b=_storage(out,'ssd');out.mkdir();res=resources()
write_new(out/'criteria.json',dict(previous=reference(old/'results.json'),source_manifest=reference(manifest),changed_tests=changed,runtime_source_unchanged=True,groups_to_rerun=[0,6],reused_passed_groups=[1,2,3,4,5,7],workers=2,resources=res,historical_input=reference(history),physical_steps=0,storage_binding=b))
def run(i):
 d=out/('group_'+str(i));args=['-q','-p','no:cacheprovider','--junitxml='+str(d/'junit.xml'),'--basetemp='+str(d/'testdata')]+['simulation_validation/'+n for n in criteria['groups'][i]]
 prefix='import os,sys;sys.path.insert(0,\"src/alicia_flexible_grasp_supervisor/tests\");os.environ[\"SIMULATION_PIPELINE_HISTORY\"]='+repr(str(history))+';os.environ[\"SIMULATION_CONTACT_TOLERANCE_CRITERIA\"]='+repr(str(C/'contract_diagnostic_r1161/criteria.json'))+';import pytest;raise SystemExit(pytest.main('+repr(args)+'))'
 iso=run_isolated(d,manifest,['-c',prefix],cpus=[4+i],timeout_sec=180)
 cases=list(ET.parse(d/'junit.xml').getroot().iter('testcase')) if (d/'junit.xml').exists() else []
 bad=[c.attrib for c in cases if any(x.tag in ('failure','error','skipped') for x in c)]
 row=dict(group=i,files=criteria['groups'][i],isolation=iso,collected=len(cases),unexpected=bad,passed=bool(iso['passed'] and cases and not bad),test_ids=[c.attrib.get('classname','')+'::'+c.attrib['name'] for c in cases],junit=reference(d/'junit.xml') if cases else None)
 print(json.dumps(dict(group=i,passed=row['passed'],collected=len(cases),unexpected=len(bad))),flush=True);return row
began=time.monotonic()
with concurrent.futures.ThreadPoolExecutor(max_workers=2) as pool:rows=list(pool.map(run,[0,6]))
combined=sorted([r for r in prior['rows'] if r['passed']]+rows,key=lambda r:r['group']);assert [r['group'] for r in combined]==list(range(8))
ids=[x for row in combined for x in row['test_ids']];assert len(ids)==len(set(ids))
result=dict(all_passed=all(r['passed'] for r in combined),rows=combined,rerun_rows=rows,total_cases=len(ids),source_manifest=reference(manifest),runtime_source_unchanged=True,exact_test_ids_no_duplicates=True,wall_sec=time.monotonic()-began,reused_passes=reference(old/'results.json'),physical_task_entries=0,simulation_phase_success=False,lift_tested=False)
write_new(out/'results.json',result);(out/'helper.py').write_bytes(Path(__file__).read_bytes());s.validate(out,expected=b)
if result['all_passed']:
 d=C/'simulation_speed_parameters_r1165';s2,b2=_storage(d,'ssd');d.mkdir()
 record=build_main_arm_speed_record(reference(C/'measured_contact_policy_r370/derived_parameters.json'),reference(C/'simulation_speed_plan_r1164/criteria.json'))
 write_new(d/'derived_parameters.json',record);write_new(d/'receipt.json',dict(parameters=reference(d/'derived_parameters.json'),checks=reference(out/'results.json'),storage_binding=b2,production_parameters_changed=False));s2.validate(d,expected=b2)
print(json.dumps(dict(all_passed=result['all_passed'],total_cases=len(ids),wall_sec=result['wall_sec'])),flush=True)
raise SystemExit(0 if result['all_passed'] else 2)
