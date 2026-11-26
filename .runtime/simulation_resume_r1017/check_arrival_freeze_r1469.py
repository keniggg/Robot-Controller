"""Freeze, collect, and run exactly 12+14 isolated Mock contracts once."""
import copy
from concurrent.futures import ThreadPoolExecutor
import json
import os
from pathlib import Path
import sys
import time
import xml.etree.ElementTree as ET

W=Path('/home/zhuyupei/alicia_wa_full/.worktrees/protocol-v3-upgrade');sys.path.insert(0,str(W))
from simulation_validation.evidence import reference,write_new
from simulation_validation.isolation import _storage,run_isolated
C=Path('/home/zhuyupei/ssd_data/实验记录/Robot-Controller/maintenance/simulation_supplement_completion_20261109T041430Z')
B=W/'.runtime/simulation_resume_r1017';draft=B/'staging_resume_r1449/arrival_freeze_observer'
root=B/'arrival_freeze_component_r1468';out=C/'arrival_freeze_checks_r1469'
previous=C/'source_manifest_r1444.json';manifest=C/'source_manifest_r1468.json'
runner=B/'run_arrival_freeze_tests_r1468.py'
assert not root.exists() and not out.exists() and not manifest.exists()
control=json.loads((C/'checkpoint/PAUSED.json').read_bytes());assert not control['user_paused']
assert control['resume']==reference(C/'resume_r1449/authorization.json')
source=json.loads(previous.read_bytes())
assert all(reference(path)['sha256']==digest for path,digest in source['canonical_source_sha256'].items())
expected={
    'arrival_input_capture.py':(draft/'proposal/arrival_input_capture.py','8f3b2c622adae7eba4cacb7921fe58e756454ed42d72a1c613c038e4dca6624d'),
    'test_arrival_input_capture.py':(B/'arrival_capture_component_r1458/tests/test_arrival_input_capture.py','8d22aadcd2ad3046c87c696bac9705a529c7aae268a7baa3b4178579a0b5b9f2'),
    'test_arrival_freeze_observer.py':(draft/'proposal/test_arrival_freeze_observer.py','cbfa6a93afa50ca64534a9308f84807e581fb74761e4a21baca769f4bc8fb754')}
for name,(path,digest) in expected.items():assert reference(path)['sha256']==digest,name
resource=dict(affinity=sorted(os.sched_getaffinity(0)),loadavg=Path('/proc/loadavg').read_text().strip(),
    memory=[line for line in Path('/proc/meminfo').read_text().splitlines() if line.startswith(('MemAvailable:','MemFree:','SwapFree:'))],
    pressure={name:Path('/proc/pressure'/Path(name)).read_text().strip() for name in ('cpu','io','memory')},
    policy='two independent test files, two workers, cpus[4,5] and[6,7]; leaves eight CPUs outside worker affinity; host load low, memory available; no physics task')
assert set((4,5,6,7))<=set(resource['affinity'])
root.mkdir();(root/'tests').mkdir()
for name,(path,digest) in expected.items():
    dest=root/name if name=='arrival_input_capture.py' else root/'tests'/name
    dest.write_bytes(path.read_bytes());assert reference(dest)['sha256']==digest
for name in ('README.md','PREPARATION.json'):(root/name).write_bytes((draft/name).read_bytes())
write_new(root/'STATIC_REVIEW.json',dict(schema=1,status='ready_for_bounded_Mock_component_validation',
    frozen_sources={name:digest for name,(path,digest) in expected.items()},tests_run_during_review=0,
    original_freeze_exactly_once=True,original_argument_and_return_exception_identity_preserved_by_static_path=True,
    no_extra_metric_depth_features_clock_check_or_tf_calls=True,copy_mutates_only_its_private_arrays=True,
    queue_put_join_share_two_second_real_wait_budget=True,whole_close_hard_two_second_bound_claimed=False,
    writer_unsealed_or_inflight_or_overflow_marks_incomplete=True,complete_common_face_replay_claimed=False,
    nonblocking_test_coverage_note='Dedicated before/after flags and source fields assertions were suggested; current lossless-copy and original mutation timing tests do not replace every explicit immutability assertion.',
    no_physics_or_production_authority=True))
files=[root/'arrival_input_capture.py',root/'tests/test_arrival_input_capture.py',root/'tests/test_arrival_freeze_observer.py',runner]
source=copy.deepcopy(source);extra={str(path):reference(path)['sha256'] for path in files}
source['canonical_source_sha256'].update(extra);source['retained_runtime_source_bindings'].update(extra)
storage,binding=_storage(out,'ssd');out.mkdir();write_new(manifest,source)
jobs=[dict(name='retained12',file='test_arrival_input_capture.py',count=12,cpus=[4,5]),
      dict(name='freeze14',file='test_arrival_freeze_observer.py',count=14,cpus=[6,7])]
write_new(out/'criteria.json',dict(schema=1,user_resume=control['resume'],source_manifest=reference(manifest),
    previous_manifest=reference(previous),frozen_sources=[reference(path) for path in files],
    preparation=reference(root/'PREPARATION.json'),static_review=reference(root/'STATIC_REVIEW.json'),
    expected_cases=26,collect_before_execution=True,workers=2,jobs=jobs,outer_entry_timeout_sec=120.,
    resource_before=resource,prior_failed_checks=reference(C/'arrival_capture_checks_r1440/results.json'),
    prior_checks_1459_historical_only=reference(C/'arrival_capture_checks_r1459/results.json'),
    comparison='constructed Mock observer contracts only; no measured-face algorithm replay, real source identity acceptance, physics or services',
    production_source_applied=False,current_simulation_wiring_applied=False,world_task_started=False,
    physics_steps=0,hardware_connected=False,automatic_retry=False,storage_binding=binding,helper=reference(__file__)))
began=time.monotonic();result=dict(schema=1,all_passed=False,source_manifest=reference(manifest),criteria=reference(out/'criteria.json'),
    previous_manifest=reference(previous),collected=0,executed=0,failures=0,errors=0,skipped=0,
    exact_collected_test_coverage=False,physical_steps=0,hardware_connected=False,
    source_or_deployment_applied=False,world_task_started=False,full_task_success_claimed=False,workers=2,shards=[])
def one_collect(job):
    path=out/('collect_'+job['name'])
    iso=run_isolated(path,manifest,[str(runner),job['file'],'--collect-only'],cpus=job['cpus'],timeout_sec=120.)
    inventory=json.loads((path/'test_inventory.json').read_bytes());ids=inventory['collected_case_ids']
    assert iso['passed'] and inventory['exitstatus']==0 and len(ids)==len(set(ids))==job['count'],job['name']
    return dict(job=job,collected_ids=ids,expected_junit_ids=inventory['expected_junit_ids'],
        collection_isolation=reference(path/'isolation_result.json'),actual_inventory=reference(path/'test_inventory.json'))
def one_run(collected):
    job=collected['job'];path=out/('run_'+job['name'])
    iso=run_isolated(path,manifest,[str(runner),job['file']],cpus=job['cpus'],timeout_sec=120.)
    inv=json.loads((path/'test_inventory.json').read_bytes());tree=ET.parse(path/'junit.xml');cases=list(tree.iter('testcase'))
    actual=[case.get('classname','')+'::'+case.get('name','') for case in cases]
    counts={kind:len(list(tree.iter(tag))) for kind,tag in [('failures','failure'),('errors','error'),('skipped','skipped')]}
    exact=(inv['collected_case_ids']==collected['collected_ids'] and sorted(actual)==sorted(collected['expected_junit_ids']))
    return dict(name=job['name'],count=job['count'],cpus=job['cpus'],collected=len(collected['collected_ids']),executed=len(cases),
        **counts,actual_junit_ids=actual,exact_collected_test_coverage=exact,
        passed=bool(iso['passed'] and inv['exitstatus']==0 and exact and len(cases)==job['count'] and not any(counts.values())),
        run_isolation=reference(path/'isolation_result.json'),run_inventory=reference(path/'test_inventory.json'),junit=reference(path/'junit.xml'))
try:
    with ThreadPoolExecutor(max_workers=2) as pool:
        collected=list(pool.map(one_collect,jobs))
    ids=[case for shard in collected for case in shard['collected_ids']]
    assert len(ids)==len(set(ids))==26
    result['collected']=len(ids)
    result['collected_cases']=write_new(out/'collected_cases.json',dict(case_ids=ids,count=len(ids),shards=collected))
    with ThreadPoolExecutor(max_workers=2) as pool:
        result['shards']=list(pool.map(one_run,collected))
    for key in ('executed','failures','errors','skipped'):result[key]=sum(shard[key] for shard in result['shards'])
    actual=[case for shard in result['shards'] for case in shard['actual_junit_ids']]
    result['exact_collected_test_coverage']=bool(len(actual)==len(set(actual))==26 and all(shard['exact_collected_test_coverage'] for shard in result['shards']))
    result['all_passed']=bool(all(shard['passed'] for shard in result['shards']) and result['exact_collected_test_coverage'])
except BaseException as exc:result['host_error']=dict(type=type(exc).__name__,message=str(exc))
result['wall_sec']=time.monotonic()-began;write_new(out/'results.json',result);storage.validate(out,expected=binding)
print(json.dumps(dict(output=str(out),**{key:result[key] for key in ('all_passed','collected','executed','failures','errors','skipped','exact_collected_test_coverage','wall_sec')},host_error=result.get('host_error')),ensure_ascii=False))
if not result['all_passed']:raise SystemExit(2)
