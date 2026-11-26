import concurrent.futures,json,sys,time,xml.etree.ElementTree as ET
from pathlib import Path
W=Path.cwd();sys.path.insert(0,str(W))
from simulation_validation.evidence import reference,write_new,checked_path
from simulation_validation.isolation import _storage,run_isolated
from simulation_validation.batch import resources
C=Path('/home/zhuyupei/ssd_data/实验记录/Robot-Controller/maintenance/simulation_supplement_completion_20261109T041430Z')
assert not json.loads((C/'checkpoint/PAUSED.json').read_bytes())['user_paused']
old=C/'handoff_finalize_checks_r1044';prior=json.loads((old/'results.json').read_bytes());criteria=json.loads((old/'criteria.json').read_bytes());manifest=C/'source_manifest_r1044.json'
assert {r['group'] for r in prior['rows'] if not r['passed']}=={0,2,6}
for p,h in json.loads(manifest.read_bytes())['canonical_source_sha256'].items():assert reference(p)['sha256']==h,p
history=C/'render_states_r874/historical_inputs.json';h=json.loads(history.read_bytes());assert len(h['captures'])==120;checked_path(h['manifest'])
o=C/'handoff_finalize_checks_r1055';s,b=_storage(o,'ssd');o.mkdir();res=resources()
write_new(o/'criteria.json',dict(kind='test_harness_only_dependency_repair',previous=reference(old/'results.json'),
 source_manifest=reference(manifest),runtime_source_unchanged=True,groups_to_rerun=[0,2,6],
 reused_passed_groups=[1,3,4,5,7],workers=3,cpus=[4,6,10],resources=res,
 cause='test runner omitted original tests import roots and required historical-state environment; no runtime gate was reached by affected fixtures',
 historical_input=reference(history),production_test_roots=[str(W/'src/alicia_flexible_grasp_supervisor/tests'),str(W/'src/alicia_grasp_modes/tests')],
 physical_steps=0,storage_binding=b))
def run(i):
 d=o/('group_'+str(i));args=['-q','-p','no:cacheprovider','--junitxml='+str(d/'junit.xml'),'--basetemp='+str(d/'testdata')]+['simulation_validation/'+n for n in criteria['groups'][i]]
 prefix='import os,sys;sys.path[:0]='+repr([str(W/'src/alicia_flexible_grasp_supervisor/tests'),str(W/'src/alicia_grasp_modes/tests')])+';os.environ["SIMULATION_PIPELINE_HISTORY"]='+repr(str(history))+';import pytest;raise SystemExit(pytest.main('+repr(args)+'))'
 iso=run_isolated(d,manifest,['-c',prefix],cpus=[4+i],timeout_sec=180)
 cases=list(ET.parse(d/'junit.xml').getroot().iter('testcase')) if (d/'junit.xml').exists() else []
 bad=[c.attrib for c in cases if any(x.tag in ('failure','error','skipped') for x in c)]
 row=dict(group=i,files=criteria['groups'][i],isolation=iso,collected=len(cases),unexpected=bad,passed=bool(iso['passed'] and cases and not bad),junit=reference(d/'junit.xml') if cases else None)
 print(json.dumps(dict(group=i,passed=row['passed'],collected=len(cases),unexpected=len(bad))),flush=True);return row
began=time.monotonic()
with concurrent.futures.ThreadPoolExecutor(max_workers=3) as pool:rows=list(pool.map(run,[0,2,6]))
combined=sorted([r for r in prior['rows'] if r['passed']]+rows,key=lambda r:r['group'])
assert [r['group'] for r in combined]==list(range(8))
result=dict(all_passed=all(r['passed'] for r in combined),rows=combined,rerun_rows=rows,total_cases=sum(r['collected'] for r in combined),
 source_manifest=reference(manifest),runtime_source_unchanged=True,exact_file_set_no_duplicates=True,
 original_prediction_qualification_sources_unchanged=prior['original_prediction_qualification_sources_unchanged'],
 wall_sec=time.monotonic()-began,reused_passes=reference(old/'results.json'),physical_task_entries=0,simulation_phase_success=False,lift_tested=False)
write_new(o/'results.json',result);(o/'helper.py').write_bytes(Path(__file__).read_bytes());s.validate(o,expected=b)
print(json.dumps(dict(all_passed=result['all_passed'],total_cases=result['total_cases'],wall_sec=result['wall_sec'])),flush=True)
raise SystemExit(0 if result['all_passed'] else 2)
