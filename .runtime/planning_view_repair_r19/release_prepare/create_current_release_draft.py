#!/usr/bin/python3
"""Create one external-disk release draft from one sealed native full run.

Preparation only: this file has not been invoked to build a release. Its main
entry reads immutable evidence and creates one new JSON file; it never starts
ROS, a process, a service, a camera, or a robot operation. No fallback storage.
"""
import argparse
import hashlib
import json
import math
import os
from pathlib import Path
import re
import sys
import time

W = Path(__file__).resolve().parents[3]
M = Path('/media/zhuyupei/SanStand')
E = M/'实验记录/Robot-Controller'
D = E/'maintenance/planning_view_repair_20261027T071214Z'
B = E/'ros_log/full_latest_gen41_restart_20261018T011222Z/gen58_resume_r1/observation_pose_fix/held_lattice_fix_r1/seed_wait_fix_r1/contact_feedback_fix_r1/actual_gen63_baseline_validation_20261023T041149Z/high_accuracy_grasp_r1/arrival_margin_repair_r1'
PATCH = dict(path=str(D/'failure_evidence/patch_review.json'),
             sha256='1c8a61c52a5f419c6f45314bb1f834b4e13be562e8dee8145dec5a59c7914c96')
POLICY = dict(path=str(D/'AGENTS.snapshot.md'),
              sha256='ba11b3f058a1347ea14ed15dd1e1b0cb8b72651d17b01a5f24a8dc8b2cda1f9d')
WRAPPER_SHA = '9ddf43824c879cfcbe84f3633f52064bd3123566d02e487561a0a5f36ff4c928'
LAUNCHER_PATH_BINDING = dict(path=str(D/'failure_evidence/native_r20_launcher_path_binding.json'),
    sha256='7ebdd0f26864e7c2921d08d48b6495b52d01a98e8cdd93c2b0d81daea6796c8d')
PRODUCTION = {
    'src/alicia_flexible_grasp_supervisor/src/alicia_flexible_grasp/grasp/contact_joint_placement.py',
    'src/alicia_flexible_grasp_supervisor/src/alicia_flexible_grasp/robot/contact_linear_compensation.py',
    'src/alicia_grasp_modes/src/alicia_grasp_modes/observation_information_uncertainty.py',
    'src/alicia_grasp_modes/src/alicia_grasp_modes/observation_view_utility.py',
    'src/alicia_grasp_modes/src/alicia_grasp_modes/observe_return_visual.py',
    'src/alicia_grasp_modes/src/alicia_grasp_modes/reachable_observation_views.py',
}
PROVENANCE_FLAGS = (
    'single_frozen_native_run', 'no_cross_version_worker_reuse',
    'native_raw_reconciliation_equal', 'exact_case_and_file_inventory',
    'source_manifest_matches_current',
)
POLICY_QUOTE = '修复完整后直接进行抓取任务，无需额外拍摄现场确认，用户会对准目标物。'


def require(ok, why):
    if not ok:
        raise RuntimeError(why)


def sha(path):
    h = hashlib.sha256()
    with Path(path).open('rb') as stream:
        for part in iter(lambda: stream.read(1024*1024), b''):
            h.update(part)
    return h.hexdigest()


def ref(path):
    path = Path(path).resolve(strict=True)
    return dict(path=str(path), sha256=sha(path))


def checked(value, *, json_value=True):
    require(type(value) is dict and set(value) == {'path', 'sha256'}, 'invalid evidence reference')
    path = Path(value['path'])
    require(path.is_absolute() and path.resolve(strict=True) == path, 'noncanonical evidence path')
    raw = path.read_bytes()
    require(hashlib.sha256(raw).hexdigest() == value['sha256'], 'evidence changed: '+str(path))
    return json.loads(raw) if json_value else raw


def contains_ref(value, reference):
    if isinstance(value, dict):
        return value == reference or any(contains_ref(v, reference) for v in value.values())
    if isinstance(value, list):
        return any(contains_ref(v, reference) for v in value)
    return False


def launcher_source_binding(launch, launch_ref):
    relative = '.runtime/planning_view_repair_r19/run_native_validation.py'
    canonical = dict(path=str(W/relative), sha256=WRAPPER_SHA)
    original = launch['launcher_source']
    evidence = dict(original_launcher_source=original, canonical_launcher_source=canonical)
    if original != canonical:
        require(original == dict(path=relative, sha256=WRAPPER_SHA), 'unknown relative launcher source')
        proof = checked(LAUNCHER_PATH_BINDING)
        require(proof.get('launch') == launch_ref and proof.get('identity') == launch['launcher']
                and proof.get('cwd') == str(W) and proof.get('source_path_resolution_verified') is True
                and proof.get('original_launcher_source') == original
                and proof.get('canonical_launcher_source') == canonical
                and proof.get('cmdline') == ['/usr/bin/python3', '-s', '-B', relative]+launch['command'][3:],
                'relative launcher lacks exact live PID/cwd/command binding')
        evidence['launcher_path_binding'] = LAUNCHER_PATH_BINDING
    checked(canonical, json_value=False)
    return evidence


def mounted():
    require(M.is_mount() and not os.statvfs(M).f_flag & os.ST_RDONLY,
            'writable mounted SanStand required; no fallback')
    device = Path('/dev/disk/by-uuid/4899-D74E')
    require(device.exists() and device.stat().st_rdev == M.stat().st_dev,
            'SanStand UUID/device differs')
    require(D.is_dir() and D.resolve() == D and D.stat().st_dev == M.stat().st_dev,
            'maintenance evidence root is not on SanStand')
    archive = json.loads((E/'grasp_records/archive_config.json').read_bytes())
    control = json.loads((E/'maintenance/storage_control.json').read_bytes())
    require(archive['upload_enabled'] is False and archive['delete_enabled'] is False
            and control['archive_policy'] == 'local_only', 'storage policy differs')


def load_readonly_validators(frozen):
    # The pinned helper is imported as a module; its CLI guard stays false.
    # Only its source/release/driver file validators are called below. In
    # particular configuration/plan/start/accept are never called here.
    path = W/'tools/full_stack_start.py'
    require(sha(path) == frozen['source_sha256']['tools/full_stack_start.py'], 'startup helper changed')
    namespace = {'__name__': '_release_draft_readonly', '__file__': str(path)}
    exec(compile(path.read_bytes(), str(path), 'exec'), namespace)
    return namespace


def source_and_reviews(args):
    freeze_ref = dict(path=str(args.frozen_sources.resolve(strict=True)), sha256=args.frozen_sources_sha256)
    review_ref = dict(path=str(args.production_review.resolve(strict=True)), sha256=args.production_review_sha256)
    frozen, review, patch = checked(freeze_ref), checked(review_ref), checked(PATCH)
    previous = checked(frozen['prior_release'])
    sources, old = frozen['source_sha256'], previous['source_sha256']
    changes = {p:dict(before_sha256=old.get(p), after_sha256=h)
               for p,h in sources.items() if old.get(p) != h}
    require(changes == frozen['changes'] and not frozen['deleted']
            and not (set(old)-set(sources)), 'frozen delta differs from prior release')
    require(review.get('reviewed') is True and review.get('open_blocking_findings') == []
            and review.get('frozen_sources') == freeze_ref
            and review.get('independent_patch_review') == PATCH,
            'root production review not bound to frozen source and independent review')
    require(review.get('exact_source_delta_count') == len(changes)
            and review.get('production_modules_changed') == len(PRODUCTION), 'review counts differ')
    actual_production = {p for p in changes if '/tests/' not in p}
    require(actual_production == PRODUCTION == set(patch['modules']), 'production delta scope differs')
    require(all(sources[p] == patch['modules'][p]['current_sha256'] for p in PRODUCTION),
            'production code differs from independent patch review')
    installation = checked(review['installation'])
    require(installation.get('installed') is True and installation.get('runtime_loaded_claimed') is False
            and installation.get('frozen_sources') == freeze_ref and installation.get('deleted_sources') == [],
            'installation evidence incomplete or not current')
    rows = installation['files']
    require(len(rows) == len(changes) and len({r['relative'] for r in rows}) == len(rows)
            and {r['relative']:dict(before_sha256=r['before_sha256'], after_sha256=r['after_sha256'])
                 for r in rows} == changes, 'installation delta differs')
    for row in rows:
        require(sha(W/row['relative']) == row['after_sha256'], 'installed file changed')
        if row['before_sha256'] is not None:
            require(row['original_backup'] and all(sha(p) == row['before_sha256']
                    for p in row['original_backup']), 'original bytes not preserved')
    for key in ('independent_transport_review', 'independent_impact_review'):
        checked(review[key])
    return freeze_ref, frozen, review_ref, review, previous, installation


def native_run(args, frozen):
    run_ref = ref(args.run)
    root = Path(run_ref['path']).parent
    require(root.parent == B and re.fullmatch(r'integrated_full_regression_r[0-9]+', root.name)
            and Path(run_ref['path']).name == 'result.json', 'must select one native full run under expected root')
    run = checked(run_ref); manifest_ref = ref(root/'manifest.json'); manifest = checked(manifest_ref)
    for record in (run, manifest):
        require(record.get('source_sha256') == frozen['source_sha256']
                and record.get('test_files') == frozen['test_files']
                and record.get('declared_test_files') == frozen['test_files']
                and record.get('excluded_files') == frozen['excluded_files']
                and record.get('complete_scope_requested') is True, 'native frozen source/scope differs')
    require(all(run.get(k) is True for k in ('passed', 'source_unchanged', 'offline_scope_complete')),
            'native run incomplete or failed')
    for key in ('changed_sources', 'external_boundary_attempts', 'bad_files', 'duplicate_cases', 'collection_skips'):
        require(run.get(key) == [], 'native run has '+key)
    rows = run['files']; outputs = [Path(row['output']) for row in rows]
    require(len(rows) == len(frozen['test_files']) and len(set(outputs)) == len(rows)
            and {r['path'] for r in rows} == set(frozen['test_files'])
            and all(p.parent == root and p.resolve(strict=True) == p
                    and re.fullmatch(r'file_[0-9]{4}', p.name) for p in outputs)
            and all(r['exitcode'] == 0 for r in rows), 'cross-run/repeated/incomplete worker outputs')
    review_ref = dict(path=str(args.regression_review.resolve(strict=True)), sha256=args.regression_review_sha256)
    provenance_ref = dict(path=str(args.provenance.resolve(strict=True)), sha256=args.provenance_sha256)
    review, provenance = checked(review_ref), checked(provenance_ref)
    require(review.get('passed') is True and review.get('issues') == []
            and review.get('source_unchanged') is True and contains_ref(review, run_ref)
            and contains_ref(review, provenance_ref), 'native review incomplete or not bound')
    require(all(provenance.get(k) is True for k in PROVENANCE_FLAGS)
            and provenance.get('run') == run_ref and provenance.get('manifest') == manifest_ref,
            'single-run raw reconciliation provenance missing')
    bindings = provenance['worker_artifact_bindings']
    require(bindings and len({r['path'] for r in bindings}) == len(bindings), 'worker artifact bindings missing/duplicate')
    for binding in bindings:
        path = Path(binding['path'])
        require(root in path.parents and path.resolve(strict=True) == path, 'foreign worker artifact binding')
        require(sha(path) == binding['sha256'], 'sealed worker bytes changed')
    bound = {r['path'] for r in bindings}
    require(all(str(p/'cases.json') in bound and str(p/'collected_before_execution.json') in bound
                and str(p/'sandbox.jsonl') in bound for p in outputs), 'raw worker audit coverage incomplete')
    return run_ref, run, manifest_ref, manifest, review_ref, provenance_ref


def resources(run_ref, run, manifest, frozen):
    root = Path(run_ref['path']).parent; out = root.with_name(root.name+'_launch')
    refs = {key:ref(out/(key+'.json')) for key in
            ('launch', 'completion', 'resource_summary', 'prelaunch_resources', 'task_window', 'launcher_cleanup')}
    data = {key:checked(value) for key,value in refs.items()}
    launch, completion, measured, preflight, window = (data[k] for k in
            ('launch','completion','resource_summary','prelaunch_resources','task_window'))
    command = launch['command']; jobs = manifest['jobs']
    require(type(jobs) is int and 1 <= jobs <= 8 and manifest['requested_jobs'] == jobs
            and command[1:] == ['-B', str(W/'.runtime/verify_integrated_failure_repair.py'),
                                   '--name', root.name, '--jobs', str(jobs)], 'native launch scope/jobs differs')
    require(launch['native_runner'] == dict(path=str(W/'.runtime/verify_integrated_failure_repair.py'),
                sha256=frozen['source_sha256']['.runtime/verify_integrated_failure_repair.py']),
            'validator provenance differs')
    refs.update(launcher_source_binding(launch, refs['launch']))
    for key in ('native_runner', 'sampler_source'):
        checked(launch[key], json_value=False)
    require(launch.get('sampler_ready_before_runner') is True
            and completion.get('native_returncode') == 0 and completion.get('sampler_returncode') == 0
            and completion.get('sampler_ended_before_runner') is False and completion.get('result') == run_ref
            and window['start_ns'] == completion['started_ns'] == launch['started_ns']
            and window['end_ns'] == completion['finished_ns'] > window['start_ns'], 'task sampling incomplete')
    require(measured['run'] == run_ref and measured['wall_sec'] == run['wall_sec']
            and measured['jobs'] == jobs == measured['requested_jobs'] == preflight['jobs']
            and manifest['affinity'] == preflight['test_affinity'], 'resource identity differs')
    require(measured.get('boundary_partial_intervals_excluded') is True
            and measured.get('single_thread_acceleration_claimed') is False
            and 0 < measured['complete_interval_coverage_fraction'] <= 1
            and math.isclose(measured['task_window_seconds'], (window['end_ns']-window['start_ns'])/1e9),
            'resource task window or claim invalid')
    worker_resources = measured['worker_resources']
    expected = {str(Path(row['output'])/'resources.txt') for row in run['files']}
    require(len(worker_resources) == len(expected)
            and {r['binding']['path'] for r in worker_resources} == expected, 'worker resource coverage differs')
    for row in worker_resources:
        checked(row['binding'], json_value=False)
    require(math.isclose(sum(r['cpu_sec'] for r in worker_resources), measured['worker_total_cpu_sec'])
            and all(math.isfinite(measured[k]) and measured[k] >= 0 for k in
                    ('worker_total_cpu_sec','host_average_busy_core_equivalents','host_iowait_fraction')),
            'invalid measured resources')
    refs['samples'] = ref(out/'resources/samples.jsonl')
    refs['sampler_manifest'] = ref(out/'resources/manifest.json')
    return refs


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    for name in ('frozen-sources','production-review','run','regression-review','provenance','output'):
        parser.add_argument('--'+name, type=Path, required=True)
    for name in ('frozen-sources','production-review','regression-review','provenance'):
        parser.add_argument('--'+name+'-sha256', required=True)
    parser.add_argument('--generation', default='PLANNING_VIEW_REPAIR_R19')
    args = parser.parse_args()
    require(sys.flags.no_user_site and not sys.flags.optimize, 'use PYTHONNOUSERSITE=1; do not optimize assertions')
    sys.dont_write_bytecode = True
    mounted()
    output = args.output.absolute()
    require(output.parent == D/'release_prepare' and output.name.endswith('.draft.json')
            and not output.exists() and not output.is_symlink(), 'output must be a new draft in reviewed SanStand folder')
    freeze_ref, frozen, source_review_ref, review, previous, installation = source_and_reviews(args)
    run_ref, run, manifest_ref, manifest, regression_review_ref, provenance_ref = native_run(args, frozen)
    resource_refs = resources(run_ref, run, manifest, frozen)
    policy = checked(POLICY, json_value=False).decode('utf-8')
    require(POLICY_QUOTE in policy, 'session policy quote differs')
    cpp = checked(previous['formal_cpp_tests'])
    require(cpp.get('passed') is True and cpp.get('source_unchanged') is True
            and cpp.get('no_hardware_or_ros_started') is True
            and cpp.get('driver_build') == previous['driver_build'] == installation['driver_build']
            and installation.get('driver_unchanged') is True
            and installation.get('rebuild_required') is False, 'CPP reuse evidence differs')
    for target in cpp['targets']:
        checked(target)
    skipped = [dict(nodeid=c['nodeid'], reason=c['skip_reason']) for c in run['case_results']
               if c['setup'] == 'skipped' or c['call'] == 'skipped']
    result = dict(schema=1, kind='current_offline_release', generation=args.generation,
        prepared_ns=time.time_ns(), passed=True, reviewed=True, installed=True,
        installation_scope='verified on-disk bytes; runtime loading is a separate acceptance',
        runtime_loaded=False, physical_grasp_verified=False, execution_authorized=False,
        automatic_grasp_authorized=False, source_sha256=frozen['source_sha256'],
        source_count=len(frozen['source_sha256']), frozen_sources=freeze_ref,
        source_delta=frozen['changes'], source_delta_count=len(frozen['changes']),
        changed_production_sources=sorted(PRODUCTION), previous_release=frozen['prior_release'],
        actual_regression=run_ref, actual_regression_manifest=manifest_ref,
        full_regression_passed=run['full_regression_passed'], offline_scope_complete=True,
        scope_name=run['scope_name'], summary=run['summary'], declared_skipped_cases=skipped,
        declared_skipped_files=run['collection_skips'], excluded_files=run['excluded_files'],
        independent_production_review=source_review_ref, independent_patch_review=PATCH,
        independent_native_regression_review=regression_review_ref, provenance=provenance_ref,
        installation=review['installation'], resource_summary=resource_refs['resource_summary'],
        actual_run_resources=resource_refs, driver_build=previous['driver_build'],
        formal_cpp_tests=previous['formal_cpp_tests'], cpp_evidence_reused=True,
        cpp_rebuild_or_rerun_claimed=False, release_builder=ref(__file__),
        session_policy=dict(reference=POLICY, quote=POLICY_QUOTE,
            extra_manual_image_confirmation_required=False, current_scene_alignment_claimed=False,
            actual_restart_request_created=False, authority_is_not_granted_by_release_artifact=True),
        historical_r18_alignment_instruction='Historical r18 restart requested new alignment after that restart; not copied as current authorization.',
        unresolved=['Fresh production native whole-arm paths and actual grasp remain unverified by this offline release.',
                    'Remote dependency readiness must be bound to the actual new node and rechecked before automatic attempt.',
                    'Any skipped case bodies and excluded files remain explicit unexecuted coverage.'])
    verifier = load_readonly_validators(frozen)
    driver_ref, driver = verifier['driver_build_evidence'](result)
    require(driver_ref == result['driver_build'] and driver['binary_sha256'] == installation['binary_sha256'],
            'driver reuse binding differs')
    result['driver_binary_sha256'] = driver['binary_sha256']
    result['release_verification'] = verifier['release_evidence'](result)
    require(result['release_verification']['skipped_cases'] == skipped
            and run['summary']['tests'] == len(run['case_results'])
            and run['summary']['skipped'] == len(skipped), 'native skip/count identity differs')
    # Verify primary immutable inputs once more before the sole publication.
    for reference in (freeze_ref, source_review_ref, run_ref, manifest_ref, regression_review_ref,
                      provenance_ref, review['installation'], PATCH, POLICY):
        checked(reference, json_value=False)
    mounted()
    output.parent.mkdir(exist_ok=True)
    require(output.parent.resolve() == output.parent and output.parent.stat().st_dev == M.stat().st_dev,
            'draft destination moved off SanStand')
    raw = (json.dumps(result, ensure_ascii=False, indent=2, allow_nan=False)+'\n').encode()
    with output.open('xb') as stream:
        stream.write(raw); stream.flush(); os.fsync(stream.fileno())
    require(output.read_bytes() == raw, 'draft readback differs')
    print(json.dumps(dict(draft=ref(output), summary=result['summary'],
        full_regression_passed=result['full_regression_passed'], runtime_loaded=False,
        hardware_actions_performed=False), ensure_ascii=False))


if __name__ == '__main__':
    main()
