import concurrent.futures,json,os,sys,threading,time,xml.etree.ElementTree as ET
from pathlib import Path
W=Path.cwd();sys.path.insert(0,str(W))
from simulation_validation.evidence import reference,write_new
from simulation_validation.freeze import freeze
from simulation_validation.isolation import _storage,run_isolated
from simulation_validation.batch import resources
C=Path('/home/zhuyupei/ssd_data/实验记录/Robot-Controller/maintenance/simulation_supplement_completion_20261109T041430Z')
assert not json.loads((C/'checkpoint/PAUSED.json').read_bytes())['user_paused']
groups=[
 ['test_reference_write_barrier.py'],
 ['test_virtual_execution.py'],
 ['test_gated_reference_coordinate.py'],
 ['test_virtual_feedback.py','test_actuation_response_candidate.py'],
 ['test_sensor_finalization.py','test_finalization_watchdog.py'],
 ['test_render_spool.py','test_render_channel.py'],
 ['test_sensor_process.py','test_pipelined_rgbd.py'],
 ['test_worker_finalization.py','test_graph_failure_evidence.py','test_runtime_finalization_wiring.py'],
]
assert len({n for g in groups for n in g})==sum(map(len,groups))
assert all((W/'simulation_validation'/n).is_file() for g in groups for n in g)
o=C/'handoff_finalize_checks_r1044';s,b=_storage(o,'ssd');o.mkdir()
old=json.loads((C/'source_manifest_r1029.json').read_bytes());new=freeze(C/'source_audit_r612.json')
changes={p:(old['canonical_source_sha256'].get(p),h) for p,h in new['canonical_source_sha256'].items() if old['canonical_source_sha256'].get(p)!=h}
allowed={'reference_write_barrier.py','test_reference_write_barrier.py','virtual_execution.py','production_sensor_graph.py','a_physics_run.py','a_physics_worker.py','sensor_finalization.py','test_sensor_finalization.py','render_spool.py','render_channel.py','sensor_process.py','finalization_watchdog.py','test_finalization_watchdog.py','test_render_spool.py','worker_finalization.py','test_worker_finalization.py','test_runtime_finalization_wiring.py'}
assert all(Path(p).parent==W/'simulation_validation' and Path(p).name in allowed for p in changes),changes
assert set(old['canonical_source_sha256'])<=set(new['canonical_source_sha256'])
manifest=C/'source_manifest_r1044.json';write_new(manifest,new)
q=json.loads((C/'contact_requalification_r929/qualification/qualification.json').read_bytes())
assert all(reference(p)['sha256']==h for p,h in q['binding']['sources'].items())
r=resources();assert len(r['affinity'])>=12 and r['memory']['MemAvailable']>8*1024**3
assert float(r['loadavg'].split()[0])<8 and r['cpu_quota_us'] in (None,'-1')
assert os.statvfs(C).f_bavail*os.statvfs(C).f_frsize>7*1024**3
write_new(o/'criteria.json',dict(created_utc_ns=time.time_ns(),source_manifest=reference(manifest),source_changes=changes,
 plans=[reference(C/p) for p in ['reference_barrier_plan_r1038/criteria.json','finalization_plan_r1041/criteria.json']],
 workers=8,worker_cpus=list(range(4,12)),groups=groups,resources=r,
 scheduling_basis='eight independent frozen-input groups, each pinned to one of CPUs4..11; CPUs0..3 retained for display/control; available memory/load and IO pressure captured',
 timeout_sec_per_group=180,physical_task_entries=0,original_prediction_qualification_sources_unchanged=len(q['binding']['sources']),storage_binding=b))
stop=threading.Event();samples=[]
def sample():
 while not stop.wait(.5):samples.append(resources())
sampler=threading.Thread(target=sample,daemon=True);sampler.start();began=time.monotonic()
def run(i):
 d=o/('group_'+str(i));args=['-q','-p','no:cacheprovider','--junitxml='+str(d/'junit.xml'),'--basetemp='+str(d/'testdata')]+['simulation_validation/'+n for n in groups[i]]
 iso=run_isolated(d,manifest,['-c','import pytest;raise SystemExit(pytest.main('+repr(args)+'))'],cpus=[4+i],timeout_sec=180)
 cases=list(ET.parse(d/'junit.xml').getroot().iter('testcase')) if (d/'junit.xml').exists() else []
 failed=[dict(name=c.attrib,failures=[x.attrib for x in list(c) if x.tag in ('failure','error','skipped')]) for c in cases if any(x.tag in ('failure','error','skipped') for x in c)]
 row=dict(group=i,files=groups[i],isolation=iso,collected=len(cases),unexpected=failed,passed=bool(iso['passed'] and cases and not failed),junit=reference(d/'junit.xml') if cases else None)
 print(json.dumps(dict(group=i,passed=row['passed'],collected=len(cases),unexpected=len(failed))),flush=True);return row
try:
 with concurrent.futures.ThreadPoolExecutor(max_workers=8) as pool:rows=list(pool.map(run,range(8)))
finally:
 stop.set();sampler.join();write_new(o/'resource_samples.json',samples)
result=dict(all_passed=all(row['passed'] for row in rows),rows=rows,total_cases=sum(row['collected'] for row in rows),
 exact_file_set_no_duplicates=True,wall_sec=time.monotonic()-began,resource_after=resources(),source_manifest=reference(manifest),
 original_prediction_qualification_sources_unchanged=len(q['binding']['sources']),physical_task_entries=0,simulation_phase_success=False,lift_tested=False)
write_new(o/'results.json',result);(o/'helper.py').write_bytes(Path(__file__).read_bytes());s.validate(o,expected=b)
print(json.dumps(dict(all_passed=result['all_passed'],total_cases=result['total_cases'],wall_sec=result['wall_sec'])),flush=True)
raise SystemExit(0 if result['all_passed'] else 2)
