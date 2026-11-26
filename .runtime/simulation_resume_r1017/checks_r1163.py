import concurrent.futures,json,sys,time,xml.etree.ElementTree as ET
from pathlib import Path
W=Path.cwd();sys.path.insert(0,str(W))
from simulation_validation.evidence import reference,write_new
from simulation_validation.freeze import freeze
from simulation_validation.isolation import _storage,run_isolated
from simulation_validation.batch import resources
C=Path('/home/zhuyupei/ssd_data/实验记录/Robot-Controller/maintenance/simulation_supplement_completion_20261109T041430Z')
assert not json.loads((C/'checkpoint/PAUSED.json').read_bytes())['user_paused']
o=C/'logic_speed_checks_r1163';s,b=_storage(o,'ssd');o.mkdir()
old=json.loads((C/'source_manifest_r1147.json').read_bytes());new=freeze(C/'source_audit_r612.json')
changed={p:h for p,h in new['canonical_source_sha256'].items() if old['canonical_source_sha256'].get(p)!=h}
assert {Path(p).name for p in changed}=={'a_physics_run.py','a_physics_worker.py','production_sensor_graph.py','sensor_finalization.py','sensor_process.py','test_sensor_finalization.py','test_sensor_process.py','simulation_parameter_record.py','contact_linear_tolerance_candidate.py','test_contact_linear_tolerance_candidate.py','contact_tolerance_native_replay.cpp','test_contact_tolerance_native_replay.py','test_contact_tolerance_wiring.py','test_sealing_live_supervisor.py','test_simulation_speed_record.py'},changed
for item in old.get('additional_executable_bindings',[]):
 assert reference(item['path'])['sha256']==item['sha256'];new['canonical_source_sha256'][item['path']]=item['sha256']
new['additional_executable_bindings']=old.get('additional_executable_bindings',[])
manifest=C/'source_manifest_r1163.json';write_new(manifest,new)
q=json.loads((C/'contact_requalification_r929/qualification/qualification.json').read_bytes());assert {Path(p).name for p,h in q['binding']['sources'].items() if reference(p)['sha256']!=h}=={'simulation_parameter_record.py'}
files=[['test_contact_tolerance_native_replay.py'], ['test_contact_linear_tolerance_candidate.py', 'test_contact_tolerance_wiring.py'], ['test_sensor_process.py'], ['test_sensor_finalization.py', 'test_sealing_live_supervisor.py', 'test_runtime_finalization_wiring.py', 'test_worker_finalization.py'], ['test_simulation_speed_record.py', 'test_simulation_parameter_record.py', 'test_closure_phase.py'], ['test_contact_geometry_baseline_candidate.py', 'test_contact_baseline_wiring.py', 'test_post_commit_stationary_candidate.py'], ['test_render_functional_integration.py', 'test_pipelined_rgbd.py'], ['test_closure_contact_reference.py', 'test_closure_phase_adapter.py', 'test_closure_world_evidence.py', 'test_finalization_watchdog.py']]
r=resources();assert r['memory']['MemAvailable']>7*1024**3 and len(r['affinity'])>=12 and float(r['loadavg'].split()[0])<8
write_new(o/'criteria.json',dict(plans=[reference(C/'contract_diagnostic_r1161/criteria.json'),reference(C/'sealing_clock_plan_r1162/criteria.json'),reference(C/'simulation_speed_plan_r1164/criteria.json')],resume=reference(C/'resume_r1124/authorization.json'),source_manifest=reference(manifest),source_changes=changed,
 groups=files,workers=min(8,len(files)),cpus=[[4+i] for i in range(len(files))],basis='eight independent bounded native/candidate/sealing/speed contract groups; reserve CPUs0..3; no active physics, changed parameterbinding requires separate requalification',resources=r,timeout_sec_per_group=180,physical_steps=0,storage_binding=b))
def run(item):
 i,name=item;d=o/('group_'+str(i));args=['-q','-p','no:cacheprovider','--junitxml='+str(d/'junit.xml'),'--basetemp='+str(d/'testdata'),]+['simulation_validation/'+n for n in name]
 iso=run_isolated(d,manifest,['-c',"import os,sys;os.environ['SIMULATION_CONTACT_TOLERANCE_CRITERIA']="+repr(str(C/'contract_diagnostic_r1161/criteria.json'))+";sys.path.insert(0,'src/alicia_flexible_grasp_supervisor/tests');import pytest;raise SystemExit(pytest.main("+repr(args)+'))'],cpus=[4+i],timeout_sec=180)
 cases=list(ET.parse(d/'junit.xml').getroot().iter('testcase')) if (d/'junit.xml').exists() else []
 bad=[c.attrib for c in cases if any(x.tag in ('failure','error','skipped') for x in c)]
 row=dict(group=i,files=name,isolation=iso,collected=len(cases),unexpected=bad,passed=bool(iso['passed'] and cases and not bad),test_ids=[c.attrib.get('classname','')+'::'+c.attrib['name'] for c in cases],junit=reference(d/'junit.xml') if cases else None)
 print(json.dumps(dict(files=name,passed=row['passed'],cases=len(cases),unexpected=len(bad))),flush=True);return row
began=time.monotonic()
with concurrent.futures.ThreadPoolExecutor(max_workers=len(files)) as pool:rows=list(pool.map(run,enumerate(files)))
ids=[x for row in rows for x in row['test_ids']];assert len(ids)==len(set(ids))
result=dict(all_passed=all(x['passed'] for x in rows),rows=rows,pytest_cases=len(ids),exact_test_ids_no_duplicates=True,source_manifest=reference(manifest),wall_sec=time.monotonic()-began,resource_after=resources(),physical_steps=0,simulation_phase_success=False,lift_tested=False)
write_new(o/'results.json',result);(o/'helper.py').write_bytes(Path(__file__).read_bytes());s.validate(o,expected=b);print(json.dumps(dict(all_passed=result['all_passed'],pytest_cases=len(ids),wall_sec=result['wall_sec'])),flush=True)
raise SystemExit(0 if result['all_passed'] else 2)
