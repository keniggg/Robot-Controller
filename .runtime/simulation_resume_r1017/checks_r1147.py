import concurrent.futures,json,sys,time,xml.etree.ElementTree as ET
from pathlib import Path
W=Path.cwd();sys.path.insert(0,str(W))
from simulation_validation.evidence import reference,write_new
from simulation_validation.freeze import freeze
from simulation_validation.isolation import _storage,run_isolated
from simulation_validation.batch import resources
C=Path('/home/zhuyupei/ssd_data/实验记录/Robot-Controller/maintenance/simulation_supplement_completion_20261109T041430Z')
assert not json.loads((C/'checkpoint/PAUSED.json').read_bytes())['user_paused']
o=C/'render_functional_checks_r1147';s,b=_storage(o,'ssd');o.mkdir()
old=json.loads((C/'source_manifest_r1137.json').read_bytes());new=freeze(C/'source_audit_r612.json')
changed={p:h for p,h in new['canonical_source_sha256'].items() if old['canonical_source_sha256'].get(p)!=h}
assert {Path(p).name for p in changed}=={'render_wire_v2.py','test_render_functional_policy.py','windows_render_worker.py','test_windows_render_failure_context.py','test_render_functional_integration.py','render_channel.py','sensor_process.py','sensor_process_replay.py','render_broker.py','a_physics_run.py','a_physics_worker.py','test_render_wire_v2.py'},changed
for item in old.get('additional_executable_bindings',[]):
 assert reference(item['path'])['sha256']==item['sha256'];new['canonical_source_sha256'][item['path']]=item['sha256']
new['additional_executable_bindings']=old.get('additional_executable_bindings',[])
manifest=C/'source_manifest_r1147.json';write_new(manifest,new)
q=json.loads((C/'contact_requalification_r929/qualification/qualification.json').read_bytes());assert all(reference(p)['sha256']==h for p,h in q['binding']['sources'].items())
files=[['test_render_functional_policy.py'],['test_windows_render_failure_context.py'],['test_render_functional_integration.py'],['test_render_wire_v2.py','test_render_channel.py'],['test_sensor_process.py','test_sensor_finalization.py'],['test_render_broker.py','test_render_discovery_connection.py'],['test_render_qualification.py','test_runtime_finalization_wiring.py'],['test_pixel_center_depth.py','test_render_state.py']]
r=resources();assert r['memory']['MemAvailable']>7*1024**3 and len(r['affinity'])>=12 and float(r['loadavg'].split()[0])<8
write_new(o/'criteria.json',dict(plan=reference(C/'render_functional_policy_r1146/criteria.json'),resume=reference(C/'resume_r1124/authorization.json'),source_manifest=reference(manifest),source_changes=changed,
 groups=files,workers=min(8,len(files)),cpus=[[4+i] for i in range(len(files))],basis='eight independent affected wire,worker,sensor,qualification groups; reserve CPUs0..3; physics/contact qualification sources unchanged',resources=r,timeout_sec_per_group=120,physical_steps=0,storage_binding=b))
def run(item):
 i,name=item;d=o/('group_'+str(i));args=['-q','-p','no:cacheprovider','--junitxml='+str(d/'junit.xml'),'--basetemp='+str(d/'testdata'),]+['simulation_validation/'+n for n in name]
 iso=run_isolated(d,manifest,['-c','import pytest;raise SystemExit(pytest.main('+repr(args)+'))'],cpus=[4+i],timeout_sec=120)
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
