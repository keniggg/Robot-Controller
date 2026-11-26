import concurrent.futures,json,sys,time,xml.etree.ElementTree as ET
from pathlib import Path
W=Path.cwd();sys.path.insert(0,str(W))
from simulation_validation.evidence import reference,write_new
from simulation_validation.freeze import freeze
from simulation_validation.isolation import _storage,run_isolated
from simulation_validation.batch import resources
C=Path('/home/zhuyupei/ssd_data/实验记录/Robot-Controller/maintenance/simulation_supplement_completion_20261109T041430Z')
assert not json.loads((C/'checkpoint/PAUSED.json').read_bytes())['user_paused']
assert json.loads((C/'render_phase_trace_checks_r1084/results.json').read_bytes())['all_passed']
o=C/'render_shutdown_checks_r1094';s,b=_storage(o,'ssd');o.mkdir()
old=json.loads((C/'source_manifest_r1084.json').read_bytes());new=freeze(C/'source_audit_r612.json')
for p,h in old['canonical_source_sha256'].items():assert reference(p)['sha256']==h,p
for item in old.get('additional_executable_bindings',[]):new['canonical_source_sha256'][item['path']]=item['sha256']
(o/'test_render_stop_owned_r1092.py').write_bytes(Path('/tmp/test_render_stop_owned_r1092.py').read_bytes())
extras=[W/'.runtime/simulation_resume_r1017/history_trace_probe_r1093.py',W/'.runtime/simulation_resume_r1017/render_stop_owned_r1092.py',o/'test_render_stop_owned_r1092.py']
for p in extras:new['canonical_source_sha256'][str(p)]=reference(p)['sha256']
new['additional_executable_bindings']=old.get('additional_executable_bindings',[])+[reference(p) for p in extras]
changed={p:h for p,h in new['canonical_source_sha256'].items() if old['canonical_source_sha256'].get(p)!=h}
assert set(changed)=={str(p) for p in extras},changed
manifest=C/'source_manifest_r1094.json';write_new(manifest,new)
(o/'history_probe_root_review_r1085.md').write_bytes(Path('/tmp/history_probe_root_review_r1085.md').read_bytes())
q=json.loads((C/'contact_requalification_r929/qualification/qualification.json').read_bytes());assert all(reference(p)['sha256']==h for p,h in q['binding']['sources'].items())
files=[str(o/'test_render_stop_owned_r1092.py')]
r=resources();assert r['memory']['MemAvailable']>7*1024**3 and len(r['affinity'])>=12 and float(r['loadavg'].split()[0])<8
write_new(o/'criteria.json',dict(plan=reference(C/'render_shutdown_plan_r1091/criteria.json'),resume=reference(C/'resume_r1083/authorization.json'),source_manifest=reference(manifest),source_changes=changed,
 groups=files,workers=min(8,len(files)),cpus=[[4+i] for i in range(len(files))],basis='one changed host-only stop helper; reuse the 105 unchanged HTTP/relay checks and unchanged native/baseline component evidence',resources=r,timeout_sec_per_group=120,physical_steps=0,storage_binding=b))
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
result=dict(all_passed=all(x['passed'] for x in rows),rows=rows,pytest_cases=len(ids),exact_test_ids_no_duplicates=True,source_manifest=reference(manifest),reused_http_checks=reference(C/'render_phase_trace_checks_r1084/results.json'),wall_sec=time.monotonic()-began,resource_after=resources(),physical_steps=0,simulation_phase_success=False,lift_tested=False)
write_new(o/'results.json',result);(o/'helper.py').write_bytes(Path(__file__).read_bytes());s.validate(o,expected=b);print(json.dumps(dict(all_passed=result['all_passed'],pytest_cases=len(ids),wall_sec=result['wall_sec'])),flush=True)
raise SystemExit(0 if result['all_passed'] else 2)
