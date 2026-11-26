"""Freeze and verify the candidate production patch; never apply or deploy it."""
import concurrent.futures
import copy
import hashlib
import json
import os
from pathlib import Path
import sys
import time
import xml.etree.ElementTree as ET

W = Path('/home/zhuyupei/alicia_wa_full/.worktrees/protocol-v3-upgrade')
sys.path.insert(0, str(W))
from simulation_validation.evidence import reference, write_new
from simulation_validation.isolation import _storage, run_isolated

C = Path('/home/zhuyupei/ssd_data/实验记录/Robot-Controller/maintenance/simulation_supplement_completion_20261109T041430Z')
P = W/'.runtime/simulation_resume_r1017/production_repair_candidate_r1382'
OUT = C/'production_candidate_checks_r1383'
source = C/'source_manifest_r1341.json'
assert not OUT.exists()
assert not json.loads((C/'checkpoint/PAUSED.json').read_bytes())['user_paused']
preparation = json.loads((P/'PREPARATION.json').read_bytes())
for name, digest in preparation['files'].items():
    assert reference(P/name)['sha256'] == digest, name
assert preparation['limits_changed'] is False and preparation['legacy_route_unchanged'] is True
manifest = copy.deepcopy(json.loads(source.read_bytes()))
for name, digest in manifest['canonical_source_sha256'].items():
    assert reference(name)['sha256'] == digest, name
candidate_sources = {str(p): reference(p)['sha256'] for p in sorted(P.rglob('*.py'))}
assert len(candidate_sources) == 5
manifest['canonical_source_sha256'].update(candidate_sources)
manifest['retained_runtime_source_bindings'].update(candidate_sources)
consumers = [
    'test_contact_linear_compensation.py', 'test_motion_gateway_controller_start.py',
    'test_r22_mapped_episode_independent.py', 'test_r22_dual_reference_independent.py',
    'test_observation_path_guard.py', 'test_observation_path_velocity.py',
    'test_contact_tracking_contract.py', 'test_r28_mapped_dispatch_timing.py']
jobs = [dict(name='helper', args=['--group', 'helper'])] + [
    dict(name='consumer_%02d' % i, args=['--group', 'consumer-one', '--test-file', name],
         file=reference(W/'src/alicia_flexible_grasp_supervisor/tests'/name))
    for i, name in enumerate(consumers, 1)]
assert len(os.sched_getaffinity(0)) >= 12 and set(range(4,12)) <= os.sched_getaffinity(0)
storage, binding = _storage(OUT, 'ssd')
OUT.mkdir()
write_new(OUT/'source_manifest.json', manifest)
criteria = dict(schema=1, at_utc_ns=time.time_ns(), candidate_preparation=reference(P/'PREPARATION.json'),
    candidate_patch=reference(P/'production_candidate.patch'), source_manifest=reference(OUT/'source_manifest.json'),
    previous_source_manifest=reference(source), candidate_sources=candidate_sources,
    jobs=jobs, consumer_files=8, candidate_helper_files=1, helper_expected_collected=83,
    collect_all_case_ids_before_execution=True, required_case_coverage='exact same per-job IDs at collection and execution, no omissions or duplicates',
    maximum_parallel_workers=8, cpu_sets=list(range(4,12)), load_average=os.getloadavg(),
    resource_budget_basis='12 available CPUs, about 11GiB available RAM at preflight, eight independent files; reserve CPUs0-3',
    isolated_wall_limit_per_group_sec=120., automatic_retry=False,
    order='collect all nine files, then run candidate helper; only on helper success run eight original consumers',
    production_files_read_only=True, patch_applied=False, hardware_connected=False,
    physical_steps=0, full_chain_reexecuted=False, historical_failures_claimed_repaired=False,
    scope='mapped contact geometry production candidate; original nonmapped branch retained; targeted tests only',
    storage_binding=binding, helper=reference(__file__))
write_new(OUT/'criteria.json', criteria)
started = time.monotonic()
records = []

def run(job, stage, index):
    path = OUT/(stage+'_'+job['name'])
    args = [str(P/'run_targeted.py'), *job['args']]
    if stage == 'collect':
        args += ['--collect-only']
    record = dict(job=job['name'], stage=stage, output=str(path))
    try:
        iso = run_isolated(path, OUT/'source_manifest.json', args,
                           cpus=[4+(index%8)], timeout_sec=120.)
        record['isolation'] = iso
        f = path/'candidate_import_receipt.json'
        receipt = json.loads(f.read_bytes()) if f.exists() else None
        record['candidate_import_receipt'] = reference(f) if f.exists() else None
        record['collected_case_ids'] = receipt.get('collected_case_ids', []) if receipt else []
        record['exitstatus'] = receipt.get('exitstatus') if receipt else None
        record['modules'] = receipt.get('candidate_modules') if receipt else None
        if receipt:
            for name, ref in receipt['candidate_modules'].items():
                expected = P/'src/alicia_flexible_grasp_supervisor/src/alicia_flexible_grasp/robot'/(name+'.py')
                assert ref == reference(expected), 'candidate module bytes/path not exercised'
        record['complete'] = bool(iso['passed'] and receipt and receipt['exitstatus'] == 0
            and record['collected_case_ids'] and len(set(record['collected_case_ids'])) == len(record['collected_case_ids']))
        if stage == 'run' and (path/'junit.xml').exists():
            root = ET.parse(path/'junit.xml').getroot()
            suites = [root] if root.tag == 'testsuite' else list(root.iter('testsuite'))
            record['junit'] = {k: sum(int(s.get(k,0)) for s in suites) for k in ('tests','failures','errors','skipped')}
            record['complete'] = bool(record['complete'] and record['junit']['failures'] == 0
                and record['junit']['errors'] == 0 and record['junit']['skipped'] == 0
                and record['junit']['tests'] == len(record['collected_case_ids']))
    except BaseException as exc:
        record.update(complete=False, error=dict(type=type(exc).__name__, message=str(exc)))
    return record

with concurrent.futures.ThreadPoolExecutor(max_workers=8) as pool:
    collected = list(pool.map(lambda ij: run(ij[1], 'collect', ij[0]), enumerate(jobs)))
records += collected
ids = [node for row in collected for node in row.get('collected_case_ids', [])]
collection_complete = all(r['complete'] for r in collected) and len(ids) == len(set(ids))
executed = []
if collection_complete and len(collected[0]['collected_case_ids']) == 83:
    first = run(jobs[0], 'run', 0)
    records.append(first)
    executed.append(first)
    if first['complete']:
        with concurrent.futures.ThreadPoolExecutor(max_workers=8) as pool:
            remaining = list(pool.map(lambda ij: run(ij[1], 'run', ij[0]), enumerate(jobs[1:])))
        executed += remaining
        records += remaining
same_ids = (len(executed) == len(jobs) and all(
    a['job'] == b['job'] and a.get('collected_case_ids') == b.get('collected_case_ids')
    for a,b in zip(collected, executed)))
all_passed = bool(collection_complete and same_ids and all(x['complete'] for x in executed))
production_unchanged = all(reference(name)['sha256'] == digest
    for name, digest in json.loads(source.read_bytes())['canonical_source_sha256'].items())
assert production_unchanged
result = dict(schema=1, criteria=reference(OUT/'criteria.json'), all_passed=all_passed,
    collection_complete=collection_complete, exact_collected_test_coverage=same_ids,
    total_collected=len(ids), total_executed=sum(len(x.get('collected_case_ids', [])) for x in executed),
    executed_groups=len(executed), declared_groups=len(jobs), records=records,
    total_failures=sum(x.get('junit',{}).get('failures',0) for x in executed),
    total_errors=sum(x.get('junit',{}).get('errors',0) for x in executed),
    total_skipped=sum(x.get('junit',{}).get('skipped',0) for x in executed),
    wall_sec=time.monotonic()-started, original_frozen_sources_unchanged=production_unchanged,
    candidate_patch_applied=False, production_deployed=False, physical_steps=0,
    full_chain_reexecuted=False, hardware_success=False,
    historical_failures_claimed_repaired=False)
write_new(OUT/'results.json', result)
storage.validate(OUT, expected=binding)
print(json.dumps({k: result[k] for k in ('all_passed','collection_complete','exact_collected_test_coverage',
    'total_collected','total_executed','executed_groups','total_failures','total_errors','total_skipped','wall_sec')}, ensure_ascii=False))
