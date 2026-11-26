"""Freeze isolated caller candidate, collect five files, execute their exact IDs."""
from concurrent.futures import ThreadPoolExecutor
import copy,json,sys,time,xml.etree.ElementTree as ET
from pathlib import Path
W=Path('/home/zhuyupei/alicia_wa_full/.worktrees/protocol-v3-upgrade');sys.path.insert(0,str(W))
from simulation_validation.evidence import reference,write_new
from simulation_validation.isolation import _storage,run_isolated
from simulation_validation.batch import resources
C=Path('/home/zhuyupei/ssd_data/实验记录/Robot-Controller/maintenance/simulation_supplement_completion_20261109T041430Z')
B=W/'.runtime/simulation_resume_r1017';root=B/'staging_resume_r1449/rgb_valid_caller_candidate'
plan=C/'rgb_valid_caller_plan_r1495';manifest=C/'source_manifest_r1496.json';out=C/'rgb_valid_caller_checks_r1497'
previous=C/'source_manifest_r1471.json';runner=root/'run_caller_contracts.py'
assert not plan.exists() and not manifest.exists() and not out.exists()
control=json.loads((C/'checkpoint/PAUSED.json').read_bytes())
assert not control['user_paused'] and control['resume']==reference(C/'resume_r1449/authorization.json')
prep=json.loads((root/'PREPARATION.json').read_bytes())
expected=json.loads((root/'ROOT_SELECTED_FILES.json').read_bytes())
assert reference(root/'PREPARATION.json')==expected['preparation']
files=[root/'scripts/unknown_tabletop_perception.py',runner,root/'tests/test_rgb_valid_caller_boundary.py']
assert [reference(p) for p in files]==expected['selected_files']
source=json.loads(previous.read_bytes());assert all(reference(p)['sha256']==h for p,h in source['canonical_source_sha256'].items())
res=resources();assert res['memory']['MemAvailable']>6*1024**3 and set(range(4,9))<=set(res['affinity'])
storage,binding=_storage(out,'ssd');plan.mkdir();out.mkdir()
source=copy.deepcopy(source);extra={str(p):reference(p)['sha256'] for p in files}
source['canonical_source_sha256'].update(extra);source['retained_runtime_source_bindings'].update(extra);write_new(manifest,source)
names=['test_measured_face_source_binding.py','test_measured_face_freeze_lock_independent.py',
       'test_measurement_live_binding_independent.py','test_unknown_rgb_validity.py','test_rgb_valid_caller_boundary.py']
jobs=[dict(name='file_%02d'%i,file=n,cpus=[4+i]) for i,n in enumerate(names)]
write_new(plan/'criteria.json',dict(schema=1,user_resume=control['resume'],previous_manifest=reference(previous),source_manifest=reference(manifest),
    preparation=expected['preparation'],review=expected['review'],selected_files=[reference(p) for p in files],
    original_script=reference(W/'src/alicia_grasp_modes/scripts/unknown_tabletop_perception.py'),
    retained_original_tests=[reference(W/'src/alicia_grasp_modes/tests'/n) for n in names[:-1]],
    candidate_only_change='normalize optional None validity at caller; preserve every explicit validity array and original guards',
    source_delta_added_only=extra,production_or_active_simulation_files_modified=False,maximum_workers=5,
    worker_policy='five independent files; single CPU each; no physics task; leaves seven CPUs outside test affinity',
    resources=res,jobs=jobs,collect_before_execution=True,entry_timeout_sec=120.,new_cases_expected=5,
    prior_four_actual_input_components=reference(C/'arrival_pure_extract_r1492/results.json'),
    original_node_calls_use_constructed_transport=True,physical_steps=0,hardware_connected=False,automatic_retry=False,
    storage_binding=binding,helper=reference(__file__)))
began=time.monotonic();result=dict(schema=1,all_passed=False,collected=0,executed=0,failures=0,errors=0,skipped=0,
    exact_collected_test_coverage=False,source_manifest=reference(manifest),criteria=reference(plan/'criteria.json'),
    physical_steps=0,hardware_connected=False,production_or_active_simulation_files_modified=False,shards=[])
def collect(job):
    path=out/('collect_'+job['name']);iso=run_isolated(path,manifest,[str(runner),'--test-file',job['file'],'--collect-only'],cpus=job['cpus'],timeout_sec=120.)
    inv=json.loads((path/'test_inventory.json').read_bytes());ids=inv['collected_case_ids']
    assert iso['passed'] and inv['exitstatus']==0 and len(ids)==len(set(ids))>0,job['name']
    if job['file']=='test_rgb_valid_caller_boundary.py':assert len(ids)==5
    assert inv['route_count']==1 and inv['spec_factory_restored'] and inv['candidate_script']==reference(files[0])
    return dict(job=job,ids=ids,expected_junit_ids=inv['expected_junit_ids'],isolation=reference(path/'isolation_result.json'),inventory=reference(path/'test_inventory.json'))
def run(col):
    job=col['job'];path=out/('run_'+job['name']);iso=run_isolated(path,manifest,[str(runner),'--test-file',job['file']],cpus=job['cpus'],timeout_sec=120.)
    inv=json.loads((path/'test_inventory.json').read_bytes());tree=ET.parse(path/'junit.xml');cases=list(tree.iter('testcase'))
    actual=[case.get('classname','')+'::'+case.get('name','') for case in cases]
    counts={kind:len(list(tree.iter(tag))) for kind,tag in [('failures','failure'),('errors','error'),('skipped','skipped')]}
    exact=inv['collected_case_ids']==col['ids'] and sorted(actual)==sorted(col['expected_junit_ids'])
    bound=inv['route_count']==1 and inv['spec_factory_restored'] and inv['candidate_script']==reference(files[0])
    return dict(name=job['name'],test_file=job['file'],executed=len(cases),**counts,actual_junit_ids=actual,
        exact_collected_test_coverage=exact,candidate_binding_verified=bound,
        passed=bool(iso['passed'] and inv['exitstatus']==0 and exact and bound and len(cases)==len(col['ids']) and not any(counts.values())),
        isolation=reference(path/'isolation_result.json'),inventory=reference(path/'test_inventory.json'),junit=reference(path/'junit.xml'))
try:
    with ThreadPoolExecutor(max_workers=5) as pool:collected=list(pool.map(collect,jobs))
    ids=[case for col in collected for case in col['ids']];assert len(ids)==len(set(ids))
    result['collected']=len(ids);result['collected_cases']=write_new(out/'collected_cases.json',dict(case_ids=ids,shards=collected))
    with ThreadPoolExecutor(max_workers=5) as pool:result['shards']=list(pool.map(run,collected))
    for key in ('executed','failures','errors','skipped'):result[key]=sum(shard[key] for shard in result['shards'])
    actual=[case for shard in result['shards'] for case in shard['actual_junit_ids']]
    result['exact_collected_test_coverage']=len(actual)==len(set(actual))==len(ids) and all(shard['exact_collected_test_coverage'] for shard in result['shards'])
    result['all_passed']=result['exact_collected_test_coverage'] and all(shard['passed'] for shard in result['shards'])
except BaseException as exc:result['host_error']=dict(type=type(exc).__name__,message=str(exc))
result['wall_sec']=time.monotonic()-began;write_new(out/'results.json',result);storage.validate(out,expected=binding)
print(json.dumps({key:result.get(key) for key in ('all_passed','collected','executed','failures','errors','skipped','exact_collected_test_coverage','wall_sec','host_error')}))
if not result['all_passed']:raise SystemExit(2)
