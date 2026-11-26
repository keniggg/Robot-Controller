import concurrent.futures,json,sys,time,xml.etree.ElementTree as ET
from pathlib import Path
W=Path.cwd();sys.path.insert(0,str(W))
from simulation_validation.evidence import reference,write_new
from simulation_validation.freeze import freeze
from simulation_validation.isolation import _storage,run_isolated
from simulation_validation.batch import resources
C=Path('/home/zhuyupei/ssd_data/实验记录/Robot-Controller/maintenance/simulation_supplement_completion_20261109T041430Z')
assert not json.loads((C/'checkpoint/PAUSED.json').read_bytes())['user_paused']
o=C/'post_commit_stationary_checks_r1126';s,b=_storage(o,'ssd');o.mkdir()
old=json.loads((C/'source_manifest_r1111.json').read_bytes());new=freeze(C/'source_audit_r612.json')
for item in old.get('additional_executable_bindings',[]):
 assert reference(item['path'])['sha256']==item['sha256'];new['canonical_source_sha256'][item['path']]=item['sha256']
new['additional_executable_bindings']=old.get('additional_executable_bindings',[])
changed={p:h for p,h in new['canonical_source_sha256'].items() if old['canonical_source_sha256'].get(p)!=h}
assert {Path(p).name for p in changed}=={'a_physics_run.py','a_physics_worker.py','production_sensor_graph.py','post_commit_stationary_candidate.py','test_post_commit_stationary_candidate.py'},changed
native_source=reference(W/'.runtime/simulation_resume_r1017/arm_stationary_replay_r1125.cpp')
new['additional_executable_bindings'].append(native_source);new['canonical_source_sha256'][native_source['path']]=native_source['sha256']
manifest=C/'source_manifest_r1126.json';write_new(manifest,new)
q=json.loads((C/'contact_requalification_r929/qualification/qualification.json').read_bytes());assert all(reference(p)['sha256']==h for p,h in q['binding']['sources'].items())
files=['simulation_validation/test_post_commit_stationary_candidate.py','simulation_validation/test_reference_write_barrier.py','simulation_validation/test_gated_reference_coordinate.py','simulation_validation/test_virtual_execution.py','src/alicia_flexible_grasp_supervisor/tests/test_r22_gateway_reference_independent.py','src/alicia_flexible_grasp_supervisor/tests/test_r22_typed_client_independent.py','src/alicia_flexible_grasp_supervisor/tests/test_r28_mapped_dispatch_timing.py','src/alicia_flexible_grasp_supervisor/tests/test_physical_reference_timing_configuration.py']
r=resources();assert r['memory']['MemAvailable']>7*1024**3 and len(r['affinity'])>=12 and float(r['loadavg'].split()[0])<8
write_new(o/'criteria.json',dict(plan=reference(C/'post_commit_stationary_plan_r1125/criteria.json'),resume=reference(C/'resume_r1124/authorization.json'),source_manifest=reference(manifest),source_changes=changed,
 groups=files,workers=min(8,len(files)),cpus=[[4+i] for i in range(len(files))],basis='eight independent affected prepare/barrier/original typed and dispatch contracts; observed12CPUs load<1 and10GiBavailable; reserve CPUs0..3 for residentdisplay; unchanged GPU/native/physical qualification retained',resources=r,timeout_sec_per_group=120,physical_steps=0,storage_binding=b))
def run(item):
 i,name=item;d=o/('group_'+str(i));args=['-q','-p','no:cacheprovider','--junitxml='+str(d/'junit.xml'),'--basetemp='+str(d/'testdata'),name]
 iso=run_isolated(d,manifest,['-c','import pytest;raise SystemExit(pytest.main('+repr(args)+'))'],cpus=[4+i],timeout_sec=120)
 cases=list(ET.parse(d/'junit.xml').getroot().iter('testcase')) if (d/'junit.xml').exists() else []
 bad=[c.attrib for c in cases if any(x.tag in ('failure','error','skipped') for x in c)]
 row=dict(group=i,file=name,isolation=iso,collected=len(cases),unexpected=bad,passed=bool(iso['passed'] and cases and not bad),test_ids=[c.attrib.get('classname','')+'::'+c.attrib['name'] for c in cases],junit=reference(d/'junit.xml') if cases else None)
 print(json.dumps(dict(file=name,passed=row['passed'],cases=len(cases),unexpected=len(bad))),flush=True);return row
began=time.monotonic()
with concurrent.futures.ThreadPoolExecutor(max_workers=len(files)) as pool:rows=list(pool.map(run,enumerate(files)))
ids=[x for row in rows for x in row['test_ids']];assert len(ids)==len(set(ids))
native=o/'native_original_header'
cpp=W/'.runtime/simulation_resume_r1017/arm_stationary_replay_r1125.cpp'
script='import subprocess,json;from pathlib import Path;p=Path('+repr(str(native))+');c=subprocess.run('+repr(['/usr/bin/g++','-std=c++14','-O2','-Wall','-Wextra','-I'+str(W/'src/real-arm/alicia_d_driver/include'),str(cpp),'-o',str(native/'replay')])+',capture_output=True,text=True,timeout=30);(p/"build.log").write_text(c.stdout+c.stderr);assert c.returncode==0;r=subprocess.run([str(p/"replay")],capture_output=True,text=True,timeout=5);(p/"results.txt").write_text(r.stdout);assert r.returncode==0'
native_iso=run_isolated(native,manifest,['-c',script],cpus=[4],timeout_sec=45)
expected=json.loads((C/'arm_diagnostic_r1125/expected.json').read_bytes())
actual=(native/'results.txt').read_text()
expected_text=(C/'arm_diagnostic_r1125/results.txt').read_text()
native_pass=bool(native_iso['passed'] and actual==expected_text)
write_new(native/'exact_output_check.json',dict(passed=native_pass,expected=reference(C/'arm_diagnostic_r1125/results.txt'),actual=reference(native/'results.txt'),cases=16,scope='original header with historical evidence and explicitly synthetic valid goal/future samples; no actual physical stepping'))
result=dict(all_passed=all(x['passed'] for x in rows) and native_pass,native_original_header_passed=native_pass,native_cases=16,rows=rows,pytest_cases=len(ids),exact_test_ids_no_duplicates=True,source_manifest=reference(manifest),wall_sec=time.monotonic()-began,resource_after=resources(),physical_steps=0,simulation_phase_success=False,lift_tested=False)
write_new(o/'results.json',result);(o/'helper.py').write_bytes(Path(__file__).read_bytes());s.validate(o,expected=b);print(json.dumps(dict(all_passed=result['all_passed'],pytest_cases=len(ids),wall_sec=result['wall_sec'])),flush=True)
raise SystemExit(0 if result['all_passed'] else 2)
