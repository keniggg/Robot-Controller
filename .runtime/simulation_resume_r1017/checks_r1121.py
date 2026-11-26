import json,sys,time,xml.etree.ElementTree as ET
from pathlib import Path
W=Path.cwd();sys.path.insert(0,str(W))
from simulation_validation.evidence import reference,write_new
from simulation_validation.isolation import _storage,run_isolated
from simulation_validation.batch import resources
C=Path('/home/zhuyupei/ssd_data/实验记录/Robot-Controller/maintenance/simulation_supplement_completion_20261109T041430Z');o=C/'graph_wait_fixture_checks_r1121';s,b=_storage(o,'ssd');o.mkdir()
manifest=C/'source_manifest_r1111.json';m=json.loads(manifest.read_bytes());assert all(reference(p)['sha256']==h for p,h in m['canonical_source_sha256'].items())
prior=json.loads((C/'graph_wait_contract_checks_r1111/results.json').read_bytes());assert [r['group'] for r in prior['rows'] if not r['passed']]==[4]
parameters=reference(C/'measured_contact_policy_r370/derived_parameters.json');d=o/'group_4'
write_new(o/'criteria.json',dict(factor='test harness only: supply original checked parameter reference required by existing actual perception-child clock fixture; no runtime/test source changes',source_manifest=reference(manifest),previous=reference(C/'graph_wait_contract_checks_r1111/results.json'),original_failure='test_actual_perception_child_shares_origin_and_never_advances_time_by_waiting raised missing SIMULATION_CLOCK_PARAMETERS before running child',parameters=parameters,rerun_groups=[4],reused_groups=[0,1,2,3,5],workers=1,physical_steps=0,storage_binding=b,resources=resources()))
args=['-q','-p','no:cacheprovider','--junitxml='+str(d/'junit.xml'),'--basetemp='+str(d/'testdata'),'simulation_validation/test_task_clock.py']
code='import os,json;os.environ["SIMULATION_CLOCK_PARAMETERS"]='+repr(json.dumps(parameters))+';import pytest;raise SystemExit(pytest.main('+repr(args)+'))'
began=time.monotonic();iso=run_isolated(d,manifest,['-c',code],cpus=[8],timeout_sec=180)
cases=list(ET.parse(d/'junit.xml').getroot().iter('testcase')) if (d/'junit.xml').exists() else [];bad=[x.attrib for x in cases if any(f.tag in ('failure','error','skipped') for f in x)]
row=dict(group=4,file='test_task_clock.py',isolation=iso,collected=len(cases),unexpected=bad,passed=bool(iso['passed'] and cases and not bad),test_ids=[x.attrib.get('classname','')+'::'+x.attrib['name'] for x in cases],junit=reference(d/'junit.xml') if cases else None)
rows=sorted([row]+[r for r in prior['rows'] if r['passed']],key=lambda r:r['group']);assert [r['group'] for r in rows]==list(range(6))
ids=[x for r in rows for x in r['test_ids']];assert len(ids)==len(set(ids))
result=dict(all_passed=all(r['passed'] for r in rows),rows=rows,pytest_cases=len(ids),source_manifest=reference(manifest),runtime_source_unchanged=True,reused_checks=reference(C/'graph_wait_contract_checks_r1111/results.json'),wall_sec=time.monotonic()-began,physical_steps=0,simulation_phase_success=False,lift_tested=False)
write_new(o/'results.json',result);(o/'helper.py').write_bytes(Path(__file__).read_bytes());s.validate(o,expected=b);print(json.dumps(dict(all_passed=result['all_passed'],cases=len(ids),rerun_cases=len(cases),unexpected=bad,wall_sec=result['wall_sec'])),flush=True)
raise SystemExit(0 if result['all_passed'] else 2)
