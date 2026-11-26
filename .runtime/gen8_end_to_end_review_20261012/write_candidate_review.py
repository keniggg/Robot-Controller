#!/usr/bin/env python3
"""Bind independent offline findings to the exact delivered patch."""
import ast
import hashlib
import json
from pathlib import Path
import xml.etree.ElementTree as ET

W=Path('/home/zhuyupei/alicia_wa_full/.worktrees/protocol-v3-upgrade')
T=W/'.runtime/gen8_distance_bound_side_views_20261012'
S=Path('/media/zhuyupei/SanStand/实验记录/Robot-Controller/ros_log/full_latest_frozen_no_skin_20261012T021050Z')
A=S/'gen8_analysis'
def sha(path): return hashlib.sha256(path.read_bytes()).hexdigest()
def read(path): return json.loads(path.read_text())
def evidence(path): return dict(path=str(path),sha256=sha(path))
manifest=T/'delivery_manifest.json'
assert sha(manifest)=='a677cc37a0f8fec851145d106eeb03c370bad3963a263750ef997eeac491a8ec'
delivery=read(manifest)
for row in delivery['files']:
    assert sha(T/row['path'])==row['sha256']
    if row['base_sha256'] is not None:
        assert sha(W/row['path'])==row['base_sha256']
combined=A/'end_to_end_stage_verification_r3'
residual=A/'end_to_end_stage_residual_verification'
run=read(combined/'result.json'); last=read(residual/'result.json')
assert run['counts']==dict(tests=1172,failures=1,errors=0,skipped=0)
assert last['exit_code']==0 and last['counts']==dict(tests=2,failures=0,errors=0,skipped=0)
assert run['production_import_hashes_unchanged'] and last['production_import_hashes_unchanged']
for path,digest in run['expected_imports_sha256'].items(): assert sha(Path(path))==digest
failed=[]
for case in ET.parse(str(combined/'pytest.xml')).getroot().iter('testcase'):
    failure=case.find('failure')
    if failure is not None: failed.append((case.attrib['name'],failure.text))
assert len(failed)==1
assert failed[0][0]=='test_closed_bag_replay_rejects_failed_branch_and_has_a_passing_alternative'
assert 'replay_observation_following_readonly.py' in failed[0][1] and 'FileNotFoundError' in failed[0][1]
passed_last={c.attrib['name'] for c in ET.parse(str(residual/'pytest.xml')).getroot().iter('testcase')
             if c.find('failure') is None and c.find('error') is None}
assert failed[0][0] in passed_last
for name in ('run_fresh_grasp6d_after_alignment.py','replay_observation_following_readonly.py'):
    assert sha(W/'tools'/name)==sha(T/'tools'/name)
urdf='src/real-arm/alicia_d_descriptions/urdf/alicia_duo_with_gripper.urdf'
assert sha(W/urdf)==sha(T/urdf)
independent='src/alicia_grasp_modes/tests/test_gen8_distance_bound_independent.py'
assert sha(T/independent)==sha(W/'.runtime/gen8_end_to_end_review_20261012/test_distance_bound_independent.py')

def functions(path):
    return {n.name:ast.dump(n,include_attributes=False) for n in ast.walk(ast.parse(path.read_text()))
            if isinstance(n,(ast.FunctionDef,ast.AsyncFunctionDef))}
ast_changes={}
for row in delivery['files']:
    if row['kind']!='production': continue
    path=row['path']; before,after=functions(W/path),functions(T/path)
    changed=sorted(n for n in before.keys()&after.keys() if before[n]!=after[n])
    assert changed == (['_far_field_observation_variants'] if path.endswith('/remote_grasp6d_node.py') else [])
    assert not before.keys()-after.keys()
    ast_changes[path]=dict(changed_existing_functions=changed,added_functions=sorted(after.keys()-before.keys()),
        base_sha256=sha(W/path),candidate_sha256=sha(T/path))

test_scope=[]
excluded=[]
for item in run['command'][7:]:
    path=Path(item).resolve()
    if path.name=='test_candidate_imports.py':
        excluded.append(dict(path=item,reason='review-only staged import attestation; actual integration must bind its own actual imports'))
        continue
    if path.name=='test_runner_prewarm.py':
        excluded.append(dict(path=item,reason='historical GEN6 helper is explicitly a frozen candidate; actual launcher/auth tests must cover the installed wrapper/helper instead'))
        continue
    if path.name=='test_distance_bound_independent.py':
        mapped=independent
    elif T in path.parents:
        mapped=str(path.relative_to(T))
    elif W in path.parents:
        mapped=str(path.relative_to(W))
    else: raise AssertionError(item)
    test_scope.append(mapped)
assert independent in test_scope
assert 'src/alicia_grasp_modes/tests/test_gen8_missing_side_distance_binding.py' in test_scope
assert len(test_scope)==len(set(test_scope))

full_before=read(A/'full_generator_baseline/result.json')
full_after=read(A/'full_generator_candidate/result.json')
assert full_before['passed'] and full_before['passing_count']==106 and full_before['rejected_count']==244
assert full_after['passed'] and full_after['passing_count']==218 and full_after['rejected_count']==132
assert full_before['all_original_passing_poses_preserved'] and full_after['all_original_passing_poses_preserved']
assert not full_after['physical_actions'] and not full_after['full_path_checked']

report=dict(schema=1,passed=True,review_scope='GEN8 distance-bound missing-side proposal construction only',
    delivery_sha256=sha(manifest),delivery_manifest=str(manifest),candidate_files=delivery['files'],
    production_source_sha256=run['expected_imports_sha256'],ast_review=ast_changes,
    test_scope=test_scope,
    integration_environment=dict(worktree=str(W),ROS_MASTER_URI='http://127.0.0.1:9',
        imports='Use actual worktree src/tests and ROS_PACKAGE_PATH; do not put staged package directories on integration PYTHONPATH.',
        launcher='GEN6_TEST_WORKTREE must be actual worktree; GEN10_TEST_LAUNCHER must be actual installed wrapper. Union authorization-adapted launcher tests when installing continued authorization.'),
    review_only_tests_excluded_from_actual_scope=excluded,
    validation=dict(unique_cases_verified_across_runs=1172,
        combined=dict(result=evidence(combined/'result.json'),log=evidence(combined/'pytest.log'),
            xml=evidence(combined/'pytest.xml'),passed=1171,failed=1,
            failure='Only absent original read-only replay helper in isolated stage; no candidate behavior failure.'),
        residual=dict(result=evidence(residual/'result.json'),log=evidence(residual/'pytest.log'),
            xml=evidence(residual/'pytest.xml'),passed=2,failed=0,
            scope='Previously blocked historical path replay plus exact frozen candidate import SHA assertion.'),
        no_claim_of_single_run_1172_pass=True,
        independent_geometry_cases=43,implementation_recorded_geometry_cases=50,
        source_imports_verified_before_after=True,
        fixture_repair=dict(path='src/alicia_grasp_modes/tests/test_observation_variant_local_reuse.py',
            baseline=evidence(A/'cache_fixture_baseline.xml'),baseline_failures=27,baseline_passed=2,
            change='Explicitly stub the valid source admission prerequisite outside this cache-unit scope; keep all 26 cache invalidation cases. Production admission gate unchanged.'),
        earlier_results=[evidence(A/'end_to_end_stage_verification/result.json'),
            evidence(A/'end_to_end_stage_verification_r2/result.json')],
        unchanged_readonly_import_dependencies=[dict(path='tools/'+n,sha256=sha(W/'tools'/n))
            for n in ('run_fresh_grasp6d_after_alignment.py','replay_observation_following_readonly.py')]
            +[dict(path=urdf,sha256=sha(W/urdf))]),
    geometry_evidence=dict(counterexample=evidence(A/'distance_bound_counterexample.json'),
        baseline=evidence(A/'full_generator_baseline/result.json'),
        candidate=evidence(A/'full_generator_candidate/result.json'),
        source_audit_sha256=full_after['source_audit_sha256'],
        old_passing_poses_preserved=106,new_original_gate_passing_low_angle_candidates=112,
        total_passing=218,remaining_rejected=132,
        limitation='Original endpoint gates pass; no new full-path/IK/real-motion success is certified.'),
    conclusions=[
        'The changed helper only adjusts a minimum-angle slot whose original all-current-target gap gate rejects it at the actual centre/distance; old passing poses remain exact.',
        'Current identity and unique gap metadata bind the direction; actual generated upper-peer angle bounds repair, including existing expansion boundaries.',
        'Same original 1 micrometre construction reserve, downward optical-axis check, original same-gap and all-gap gain gates; retained measurements never recentered.',
        'Original side, support envelope, working volume, arrival projection, distinct-view, strict MoveIt and following-path gates remain in the pipeline.',
        'No contact/yield, source lifetime, ROS/monotonic phase/session deadlines, solver limits, collision samples, max-view count or motion permission changed.',
        'Review-only timeout-to-unreachable evidence-loss finding remains deferred; changing it requires separate scheduling-aware treatment.'],
    limitations=[
        'Combined offline suite spans successive contracts with controlled transports; it is not a single physical black-box end-to-end trial.',
        'Full generator replay was supplied by root and independently checked for exact counts/preservation/source bindings; no ROS service called by this review.',
        'The continued-authorization operational wrapper is outside this patch review; root integrates its separate tests and review.',
        'The original 3-second/6-start tilt search can still stop without a path; unsearched/limited-solver failures never prove mathematical unreachability.',
        'A real second-view admission, motion, measured update and physical grasp still require the original runtime guards and observation.'],
    production_modified_by_reviewer=False,motion_commands_sent=0,real_ros_service_calls=0,
    temperature_queried=False,hardware_success_claimed=False)
out=S/'verification/gen8_distance_bound_independent_review.json'
out.write_text(json.dumps(report,ensure_ascii=False,indent=2)+'\n')
print(json.dumps(dict(path=str(out),sha256=sha(out),passed=True,delivery_sha256=sha(manifest),test_scope_files=len(test_scope))))
