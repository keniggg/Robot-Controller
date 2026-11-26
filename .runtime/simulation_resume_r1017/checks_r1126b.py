import sys,json,time,concurrent.futures,xml.etree.ElementTree as ET
from pathlib import Path
W=Path.cwd();sys.path.insert(0,str(W))
from simulation_validation.evidence import reference,write_new
from simulation_validation.isolation import _storage,run_isolated
from simulation_validation.batch import resources
C=Path('/home/zhuyupei/ssd_data/实验记录/Robot-Controller/maintenance/simulation_supplement_completion_20261109T041430Z');old=C/'post_commit_stationary_checks_r1126';o=C/'post_commit_stationary_checks_r1126b';s,b=_storage(o,'ssd');o.mkdir();manifest=C/'source_manifest_r1126.json'
for p,h in json.loads(manifest.read_bytes())['canonical_source_sha256'].items():assert reference(p)['sha256']==h,p
prior=json.loads((old/'results.json').read_bytes());assert prior['native_original_header_passed'];bad=[r for r in prior['rows'] if not r['passed']];assert {r['group'] for r in bad}=={1,2}
write_new(o/'criteria.json',dict(previous=reference(old/'results.json'),only_change='test harness sys.path includes original fixture directory; runtime and test sources unchanged',groups=[r['file'] for r in bad],workers=2,basis='only two fixture-blocked groups need rerun; six passed groups and original-header16controls reused',resources=resources(),source_manifest=reference(manifest),physical_steps=0,storage_binding=b))
def run(row):
 i=row['group'];d=o/('group_'+str(i));args=['-q','-p','no:cacheprovider','--junitxml='+str(d/'junit.xml'),'--basetemp='+str(d/'testdata'),row['file']]
 code='import sys;sys.path.insert(0,'+repr(str(W/'src/alicia_flexible_grasp_supervisor/tests'))+');import pytest;raise SystemExit(pytest.main('+repr(args)+'))'
 iso=run_isolated(d,manifest,['-c',code],cpus=[4+i],timeout_sec=120);cases=list(ET.parse(d/'junit.xml').getroot().iter('testcase'));bad=[c.attrib for c in cases if any(e.tag in ('failure','error','skipped') for e in c)]
 value=dict(group=i,file=row['file'],isolation=iso,collected=len(cases),unexpected=bad,passed=bool(iso['passed'] and cases and not bad),test_ids=[c.attrib.get('classname','')+'::'+c.attrib['name'] for c in cases],junit=reference(d/'junit.xml'));print(json.dumps(dict(file=row['file'],passed=value['passed'],cases=len(cases))),flush=True);return value
start=time.monotonic()
with concurrent.futures.ThreadPoolExecutor(max_workers=2) as pool:fixed=list(pool.map(run,bad))
rows=[r for r in prior['rows'] if r['passed']]+fixed;ids=[x for r in rows for x in r['test_ids']];assert len(ids)==len(set(ids)) and len(rows)==8
result=dict(all_passed=all(r['passed'] for r in rows),pytest_cases=len(ids),rows=rows,native_original_header_passed=True,native_cases=16,native_result=reference(old/'native_original_header/exact_output_check.json'),previous_failure_retained=reference(old/'results.json'),source_manifest=reference(manifest),runtime_and_test_source_unchanged=True,exact_cases_no_duplicates=True,rerun_wall_sec=time.monotonic()-start,physical_steps=0,simulation_phase_success=False,lift_tested=False)
write_new(o/'results.json',result);(o/'helper.py').write_bytes(Path(__file__).read_bytes());s.validate(o,expected=b);print(json.dumps({k:result[k] for k in ['all_passed','pytest_cases','native_cases','rerun_wall_sec']}));raise SystemExit(0 if result['all_passed'] else 2)
