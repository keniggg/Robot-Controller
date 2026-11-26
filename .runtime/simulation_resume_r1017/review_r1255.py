"""Review the independent R1254 R5 supplemental-view through loaded-closure phase.

No physics is advanced and no missing original result is manufactured. Failed
and incomplete runs still receive a review. Only the exact owned data services
are closed, in finally, after the task itself is verified stopped.
"""
import argparse
import ast
import difflib
import collections
import datetime
import hashlib
import importlib.util
import inspect
import io
import json
import math
from pathlib import Path
import subprocess
import sys
import struct
import textwrap

W = Path('/home/zhuyupei/alicia_wa_full/.worktrees/protocol-v3-upgrade')
sys.path.insert(0, str(W))
from simulation_validation.evidence import checked_path, digest, reference, write_new
from simulation_validation.gpu_session_service import BROKER, DISPATCH, unit_info
from simulation_validation.isolation import _storage

C = Path('/home/zhuyupei/ssd_data/实验记录/Robot-Controller/maintenance/simulation_supplement_completion_20261109T041430Z')
P = C/'link_r1252/experiments/gpu_render_task_r1254/physics'
G = P/'production_graph'
TASK = 'simulation-gpu-render-task-r1254.service'
DISPLAY = 'simulation-resident-display-r1017.service'
MANIFEST = C/'source_manifest_r1248.json'
RENDER = C/'render_task_r1253'
RENDER_UNIT = 'simulation-render-data-r1253.service'
R5_POLICY = dict(schema=1, name='source_time_functional_30s_v1', warm_frame_wall_budget_sec=30.)
STOP_HELPER = W/'.runtime/simulation_resume_r1017/render_stop_owned_r1092.py'
STOP_SHA256 = '779ffea341645ac1eeeedbae0878f62b11a9d212e69b2ef1180b461286d74e94'


def inactive(info):
    return info.get('ActiveState') in ('inactive', 'failed') and info.get('MainPID') == '0'


def identity(pid):
    proc = Path('/proc')/str(pid)
    raw = (proc/'cmdline').read_bytes()
    return (raw.decode().rstrip('\0').split('\0'),
        int((proc/'stat').read_text().rsplit(')', 1)[1].split()[19]),
        hashlib.sha256(raw).hexdigest())


def close_exact(unit, module, session):
    row = dict(unit=unit, attempted=False, before=unit_info(unit))
    try:
        before = row['before']
        if before.get('ActiveState') not in ('active', 'activating', 'deactivating'):
            row['after'] = unit_info(unit)
            return row
        if module not in before.get('ExecStart', '') or str(session) not in before.get('ExecStart', ''):
            raise ValueError('ExecStart does not identify this owned activation')
        pid = int(before.get('MainPID', '0'))
        if pid <= 0:
            raise ValueError('active unit lacks a verifiable owner PID')
        bound = identity(pid)
        argv = bound[0]; index = argv.index('-m')
        if (argv[index+1:index+3] != [module, 'run']
                or argv[argv.index('--session')+1] != str(session)):
            raise ValueError('live module/session argv differs')
        if unit_info(unit).get('MainPID') != str(pid) or identity(pid) != bound:
            raise ValueError('owner changed before stop')
        row.update(attempted=True, owner=dict(pid=pid, start_ticks=bound[1], argv_sha256=bound[2]))
        stopped = subprocess.run(['systemctl', '--user', 'stop', unit],
            capture_output=True, text=True, timeout=20)
        row.update(returncode=stopped.returncode, stdout=stopped.stdout, stderr=stopped.stderr)
        if stopped.returncode:
            row['error'] = 'owned service stop returned nonzero'
    except (OSError, ValueError, IndexError, subprocess.SubprocessError) as exc:
        row['error'] = type(exc).__name__+': '+str(exc)
    row['after'] = unit_info(unit)
    return row


def positive_int(value):
    return type(value) is int and value > 0


def original_message_decoders(source_manifest=MANIFEST):
    """Pure generated messages only; importing these opens no ROS transport."""
    for directory in (W/'devel/lib/python3/dist-packages', Path('/opt/ros/noetic/lib/python3/dist-packages')):
        if str(directory) not in sys.path:
            sys.path.insert(0, str(directory))
    from alicia_d_driver.msg import PhysicalReferenceState
    from alicia_d_driver.srv import SetPhysicalReferenceRequest
    from control_msgs.msg import FollowJointTrajectoryActionGoal
    from moveit_msgs.msg import RobotTrajectory
    from sensor_msgs.msg import JointState
    types = dict(state=PhysicalReferenceState, template=SetPhysicalReferenceRequest,
                 action=FollowJointTrajectoryActionGoal, trajectory=RobotTrajectory,joint=JointState)
    frozen = json.loads(Path(source_manifest).read_bytes())['canonical_source_sha256']
    sources = {name: reference(inspect.getsourcefile(cls)) for name, cls in types.items()}
    for name in ('state', 'template'):
        ref = sources[name]
        if frozen.get(ref['path']) != ref['sha256']:
            raise ValueError('original generated message decoder differs from manifest: '+name)
    return types, sources


def message_bytes(message):
    stream = io.BytesIO()
    message.serialize(stream)
    return stream.getvalue()


def decode_original_message(kind, raw, decoders):
    """Reject trailing bytes and any generated serializer/deserializer mismatch."""
    if type(raw) is not bytes or not raw:
        raise ValueError('nonempty original message bytes required')
    value = decoders[kind]()
    value.deserialize(raw)
    if message_bytes(value) != raw:
        raise ValueError('original typed message roundtrip differs: '+kind)
    return value


def close_render_reviewed():
    row = dict(unit=RENDER_UNIT, attempted=False, before=unit_info(RENDER_UNIT))
    try:
        if reference(STOP_HELPER)['sha256'] != STOP_SHA256:
            raise ValueError('reviewed render shutdown helper changed; no stop authorized')
        spec = importlib.util.spec_from_file_location('reviewed_render_stop_r1157', STOP_HELPER)
        helper = importlib.util.module_from_spec(spec); spec.loader.exec_module(helper)
        row['helper'] = reference(STOP_HELPER)
        if inactive(row['before']):
            summaries = helper._summaries(RENDER/'broker')
            if summaries is None: raise ValueError('stopped render lacks original shutdown summaries')
            row.update(already_stopped=True, summaries=summaries)
        else:
            stopped = helper.stop_render_owned(RENDER_UNIT, RENDER/'session.json', RENDER/'broker', timeout_sec=8.)
            row.update(attempted=stopped.get('signal_sent', False), owned_stop=stopped)
            if not stopped.get('complete'):
                raise ValueError('owned graceful render shutdown incomplete; no group-stop fallback')
    except Exception as exc:
        row['error'] = type(exc).__name__+': '+str(exc)
    row['after'] = unit_info(RENDER_UNIT)
    return row


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output', type=Path, default=C/'runtime_review_r1255')
    args = parser.parse_args()
    out = args.output.absolute()
    if out.parent != C or out.resolve() != out:
        raise ValueError('new direct campaign child output required')
    task = unit_info(TASK)
    if not inactive(task):
        raise RuntimeError('task must be inactive with MainPID=0; no services stopped')
    storage, binding = _storage(out, 'ssd'); out.mkdir(); (out/'snapshots').mkdir()
    result = dict(schema=1, at_utc=datetime.datetime.now(datetime.timezone.utc).isoformat(),
        task_output=str(P), task_unit=task,
        acceptance_scope='independent supplemental-view to actual world bilateral loaded closure; no lift',
        simulation_phase_success=False, full_task_passed=False,
        full_autonomous_grasp_success=None, original_production_success_claimed=False,
        hardware_acceptance=False, real_time_performance_accepted=False,
        root_cause_confirmed=False, missing=[], parse_errors=[], evidence={}, checks={},
        reasons=[], classification='incomplete_independent_phase_evidence', storage_binding=binding)
    documents = {}; raw_files = {}

    def read(relative, *, json_data=True, required=False):
        if relative in raw_files:
            return documents.get(relative) if json_data else raw_files[relative]
        path = P/relative
        if not path.is_file():
            result['missing'].append(dict(path=relative, required=required))
            return None
        try:
            raw = path.read_bytes(); raw_files[relative] = raw
            target = out/'snapshots'/relative.replace('/', '__')
            with target.open('xb') as stream: stream.write(raw)
            assert target.read_bytes() == raw
            result['evidence'][relative] = dict(original_path=str(path),
                original_sha256=hashlib.sha256(raw).hexdigest(), bytes=len(raw),
                snapshot=reference(target), original_modified=False)
            if json_data:
                documents[relative] = json.loads(raw)
                return documents[relative]
            return raw
        except (OSError, ValueError, UnicodeDecodeError) as exc:
            result['parse_errors'].append(dict(path=relative, required=required, error=repr(exc)))
            return None

    def check(name, okay, reason):
        result['checks'][name] = bool(okay)
        if not okay: result['reasons'].append(reason)

    display_before = unit_info(DISPLAY)
    try:
        worker = read('worker_results.json', required=True)
        iso = read('isolation_result.json', required=True)
        read('stdout.log', json_data=False)
        graph = read('production_graph/results.json', required=True)
        parent = read('production_graph_process/parent_results.json')
        child = read('production_graph_process/child_results.json')
        sensor_child = read('sensor_process/child_results.json', required=True)
        sensor_parent = read('sensor_process/parent_results.json', required=True)
        sensor_runtime = read('sensor_process/runtime.json', required=True)
        sensor_configuration = read('sensor_process/configuration.json', required=True)
        sensor_request = read('sensor_process/seal_request.json', required=True)
        sensor_progress = read('sensor_process/finalization_progress.json', required=True)
        marker = read('stepping_finished.json', required=True)
        read('production_graph/original_attempt/results.json')
        for file in sorted((P/'production_graph_process').glob('timeout_*.capture.json')):
            read(str(file.relative_to(P)))
        audits = []
        for file in sorted(P.glob('imports.*.json')):
            audits.append(read(str(file.relative_to(P)), required=True))
        manifest = reference(MANIFEST) if MANIFEST.is_file() else None
        result['source_manifest'] = manifest
        isolation_ok = bool(isinstance(iso, dict) and iso.get('passed') is True
            and iso.get('returncode') == 0 and not iso.get('source_changed')
            and not iso.get('import_violations') and not iso.get('boundary_attempts')
            and iso.get('sandbox') and iso.get('seccomp') and audits
            and iso.get('imported_source_audits') == len(audits)
            and all(isinstance(a, dict) and a.get('complete') is True and not a.get('violations') for a in audits)
            and manifest and iso.get('source_manifest_sha256') == manifest['sha256'])
        check('complete_isolation_passed', isolation_ok, 'complete source/import/kernel isolation proof missing or not passed')

        # R5 admits a bounded functional transport contrast, never realtime acceptance.
        r5_errors = []; transport = dict(original_warm_budget_sec=2., selected_warm_budget_sec=30.,
            first_capture_budget_sec=120., socket_budget_sec=5., lifetime_sec=1800.,
            real_time_performance_accepted=False, render_over_original_2s=[], parent_over_original_2s=[])
        try:
            from simulation_validation.render_channel import load_session, require_qualified
            from simulation_validation.render_wire_v2 import capture_budget_sec, identity as frame_identity, validate_renderer
            session_path = RENDER/'session.json'; session = load_session(session_path)
            qualification = C/'render_activation_r1235/experiments/history/physics/history_results.json'
            kit_path = C/'windows_render_package_r1232/kit/render-kit.json'
            receipt_path = C/'windows_review_receipt_r1235/receipt.json'
            history_review_path = C/'render_activation_r1235/results.json'
            kit = json.loads(kit_path.read_bytes()); receipt = json.loads(receipt_path.read_bytes())
            history_review = json.loads(history_review_path.read_bytes())
            history = json.loads(qualification.read_bytes())
            registration_path = RENDER/'broker/worker_registration.json'
            registration = json.loads(registration_path.read_bytes())
            actual_config = read('configuration_criteria.json', required=True)
            actual_scene = read('scene/manifest.json', required=True)
            if (session.get('purpose') != 'complete_closure_task' or session.get('task_clock_mode') != 'physics'
                    or session.get('transport_policy') != R5_POLICY or capture_budget_sec(session, 1) != 30.
                    or session.get('physics_output') != str(P) or session.get('source_manifest') != manifest
                    or session.get('qualification') != reference(qualification)
                    or session.get('windows_local_review_receipt') != reference(receipt_path)
                    or session.get('worker_files') != kit['files'] or registration.get('files') != kit['files']
                    or registration.get('session_id') != session['session_id']
                    or receipt.get('reviewed') is not True or receipt.get('files') != kit['files']
                    or receipt.get('bundle_sha256') != kit['bundle_sha256']
                    or history_review.get('sensor_integrity_passed') is not True
                    or history_review.get('cleanup_complete') is not True or history_review.get('failure') is not None
                    or actual_config.get('render_session') != reference(session_path)
                    or actual_config.get('task_clock') != 'physics' or actual_config.get('virtual_execution') is not True
                    or actual_config.get('closure_phase_study') is not True
                    or not actual_config.get('closure_phase_qualification')
                    or sensor_configuration.get('render_session') != str(session_path)):
                raise ValueError('R5 session, actual task, installed files or fresh qualification binding differs')
            checked_path(receipt['document']); validate_renderer(registration['renderer'])
            require_qualified(session, actual_scene)
            transport['bindings'] = {name:reference(path) for name,path in (
                ('session',session_path),('kit',kit_path),('windows_receipt',receipt_path),
                ('qualification',qualification),('qualification_review',history_review_path),
                ('actual_registration',registration_path))}
            transport['historical_qualification'] = dict(frames=history['frames'],
                sensor_contract_passed=history['sensor_contract_passed'],
                warm_roundtrip_p95_sec=history['warm_roundtrip_p95_sec'],
                realtime_15hz_target_passed=history['realtime_15hz_target_passed'])
        except (OSError, KeyError, TypeError, ValueError, AttributeError) as exc:
            r5_errors.append(type(exc).__name__+': '+str(exc))
        check('r5_explicit_policy_and_fresh_qualification', not r5_errors,
            'R5 actual session/qualification binding unverified: '+'; '.join(r5_errors))

        timing_errors = []
        try:
            closed = read('render_channel/closed.json', required=True)
            raw = read('render_channel/events.jsonl', json_data=False, required=True)
            rows = [json.loads(line) for line in raw.splitlines() if line]
            if len(rows) > 6000: raise ValueError('render receipt count exceeds finite activation')
            for index,row in enumerate(rows):
                expected_budget = 120. if index == 0 else 30.
                elapsed = row.get('roundtrip_sec')
                if (row.get('frame_index') != index or type(elapsed) not in (int,float)
                        or not math.isfinite(elapsed) or not 0 <= elapsed < expected_budget
                        or row.get('selected_capture_wall_budget_sec') != expected_budget
                        or row.get('exceeds_original_warm_2s') is not (index > 0 and elapsed > 2.)
                        or row.get('time_source') != 'original_Ubuntu_capture_no_restamp'):
                    raise ValueError('render receipt order, selected deadline or original-overrun record differs')
                if index > 0 and elapsed > 2.:
                    transport['render_over_original_2s'].append(dict(frame_identity(row), roundtrip_sec=elapsed))
            parent_rows = sensor_parent.get('warm_capture_overrun_records')
            if not isinstance(parent_rows,list) or len(parent_rows) > 6000:
                raise ValueError('bounded parent capture overrun records required')
            seen = set()
            for row in parent_rows:
                index = row['frame_index']; began = row['capture_monotonic_ns']; completed = row['completed_monotonic_ns']
                if (type(index) is not int or not 0 < index < 6000 or index in seen
                        or not positive_int(began) or not positive_int(completed)
                        or not math.isclose(row['capture_wall_sec'], (completed-began)/1e9, rel_tol=0., abs_tol=1e-9)
                        or row['capture_wall_sec'] <= 2. or row.get('selected_budget_sec') != 30.
                        or row.get('accepted') is not (completed-began < 30_000_000_000)):
                    raise ValueError('parent original capture timing or acceptance differs')
                seen.add(index)
            transport['parent_over_original_2s'] = parent_rows
            retained = (worker or {}).get('rgbd_final_metrics', {})
            parent_metrics = retained.get('sensor_process', {})
            if (closed.get('transport_policy') != R5_POLICY or closed.get('frames') != len(rows)
                    or closed.get('warm_frames_over_original_2s') != len(transport['render_over_original_2s'])
                    or parent_metrics.get('transport_policy') != R5_POLICY
                    or parent_metrics.get('warm_capture_over_original_2s') != sum(r['accepted'] for r in parent_rows)):
                raise ValueError('actual renderer/parent metrics disagree with selected policy or overrun records')
            transport.update(render_metrics=closed, sensor_metrics=parent_metrics,
                accepted_render_frames=len(rows), original_2s_exceeded=bool(transport['render_over_original_2s'] or parent_rows),
                selected_30s_rejected_parent_frames=sum(not r['accepted'] for r in parent_rows),
                source_timestamps_rewritten=False, timing_is_actual_wall_not_source_time=True)
        except (OSError, KeyError, TypeError, ValueError, AttributeError) as exc:
            timing_errors.append(type(exc).__name__+': '+str(exc))
        transport.update(binding_errors=r5_errors, timing_evidence_errors=timing_errors)
        result['r5_transport_review'] = transport
        check('r5_capture_timing_evidence', not timing_errors,
            'R5 timing evidence incomplete: '+'; '.join(timing_errors))
        steps = worker.get('total_physical_steps') if isinstance(worker, dict) else None
        rounds = worker.get('rounds') if isinstance(worker, dict) else None
        round_zero = rounds[0] if isinstance(rounds, list) and rounds and isinstance(rounds[0], dict) else {}
        result.update(physical_steps=steps, simulation_time_sec=round_zero.get('metrics', {}).get('simulated_sec'),
            physics_wall_sec=worker.get('physics_wall_sec') if isinstance(worker, dict) else None,
            termination=round_zero.get('termination'),
            original_task_result=worker.get('original_task_result') if isinstance(worker, dict) else None,
            graph_failure=worker.get('production_graph_failure') if isinstance(worker, dict) else None,
            graph_parent_failure=parent.get('failure') if isinstance(parent, dict) else None,
            graph_child_failure=child.get('failure') if isinstance(child, dict) else None)
        result['first_failure_evidence'] = dict(physical_termination=result['termination'],
            graph_transport=result['graph_parent_failure'], graph_child=result['graph_child_failure'],
            note='preserve recorded boundaries; do not infer an unobserved root cause from timeout alone')
        check('actual_world_steps', positive_int(steps), 'positive actual world step count unavailable')

        # New post-COMMIT handoff remains separate from actual physical closure.
        post_errors=[];post_rows=[]
        prefix_post='production_graph/post_commit_stationary_candidate/'
        post_config=read(prefix_post+'configuration.json',required=True)
        post_derivation=read(prefix_post+'derivation.json',required=True)
        post_source=read(prefix_post+'isolated_reference_prepare.py',json_data=False,required=True)
        read(prefix_post+'post_commit_stationary.patch',json_data=False,required=True)
        for path in sorted((G/'post_commit_stationary_candidate').glob('*.json')):
            if len(path.stem)==6 and path.stem.isdecimal():
                post_rows.append(read(str(path.relative_to(P)),required=True))
        try:
            original=W/'src/alicia_flexible_grasp_supervisor/scripts/motion_gateway_node.py'
            adapter=W/'simulation_validation/post_commit_stationary_candidate.py'
            frozen=json.loads(MANIFEST.read_bytes())['canonical_source_sha256']
            if any(frozen.get(str(x))!=reference(x)['sha256'] for x in (original,adapter)):
                raise ValueError('post-COMMIT frozen original/adapter changed')
            if (post_config['policy']!='isolated_post_commit_original_stationary_v1'
                    or post_config['enabled'] is not True or post_config['default']!='off'
                    or post_config['scope']!=dict(qualified_phase=True,virtual_execution=True,task_clock='physics')
                    or post_config['source']!=reference(original) or post_config['adapter']!=reference(adapter)):
                raise ValueError('post-COMMIT candidate scope/source differs')
            for name in ('production_modified','production_class_modified','physical_parameters_changed',
                    'source_timestamps_changed','trajectory_start_changed','keepalive_changed','arm_predicates_changed','hardware_deployment_allowed'):
                if post_config.get(name) is not False:raise ValueError('post-COMMIT invariant '+name)
            raw=original.read_text();methods=[n for n in ast.walk(ast.parse(raw)) if isinstance(n,ast.FunctionDef) and n.name=='_prepare_physical_reference_lease']
            if len(methods)!=1:raise ValueError('prepare method not unique')
            n=methods[0];before=textwrap.dedent(''.join(raw.splitlines(True)[n.lineno-1:n.end_lineno]))
            old='        lease.commit()\n';extra='        _isolated_post_commit_stationary(self, lease)\n'
            if before.count(old)!=1 or post_source!=before.replace(old,old+extra).encode():
                raise ValueError('prepare derivative is not exact one-call insertion')
            if not post_rows or not all(isinstance(r,dict) and r.get('accepted') is True for r in post_rows):
                raise ValueError('post-COMMIT readiness not accepted in every actual invocation')
            for row in post_rows:
                for field in ('source_timestamps_changed','stationary_evidence_synthesized','keepalive_changed',
                        'trajectory_start_changed','lease_deadlines_changed','arm_predicates_changed','action_submitted','downstream_arm_retry'):
                    if row.get(field) is not False:raise ValueError('post-COMMIT call invariant '+field)
                receipts=row.get('last_receipts',[])
                if (len(receipts)!=2 or not row['boundary_source_ns']<row['accepted_source_ns']<row['fixed_trajectory_start_ns']
                        or not 0<=row['source_elapsed_sec']<row['effective_budget_sec']
                        or not all(r['stationary'] is True and r['pending_complete'] is True and r['post_commit_sdk'] is True
                            and row['boundary_source_ns']<r['sdk_ns']<=row['accepted_source_ns'] for r in receipts)):
                    raise ValueError('post-COMMIT actual paired receipt/boundary evidence differs')
        except (OSError,KeyError,TypeError,ValueError) as exc:post_errors.append(type(exc).__name__+': '+str(exc))
        result['post_commit_stationary_candidate']=dict(calls=len(post_rows),errors=post_errors,
            accepted_calls=sum(isinstance(r,dict) and r.get('accepted') is True for r in post_rows),
            snapshot_readiness_only=True,actual_ARM_and_motion_required_separately=True)
        check('post_commit_stationary_candidate',not post_errors,'post-COMMIT readiness/source proof missing or failed')

        # Candidate scheduling/evidence is a separate prerequisite. It never
        # substitutes for closed-plan, measured contact or no-lift proof below.
        baseline_errors = []; baseline_rows = []; baseline_groups = []; baseline_refs = {}
        prefix = 'production_graph/contact_geometry_baseline_candidate/'
        baseline_config = read(prefix+'configuration.json', required=True)
        baseline_derivation = read(prefix+'derivation.json', required=True)
        baseline_source = read(prefix+'isolated_contact_linear_handler.py', json_data=False, required=True)
        baseline_patch = read(prefix+'contact_geometry_baseline.patch', json_data=False, required=True)
        graph_configuration = read('production_graph/configuration_criteria.json', required=True)
        baseline_directory = G/'contact_geometry_baseline_candidate'
        for path in sorted(baseline_directory.glob('*.json')):
            if len(path.stem) == 6 and path.stem.isdecimal():
                row = read(str(path.relative_to(P)), required=True)
                baseline_rows.append(dict(index=int(path.stem), path=str(path), record=row))
        try:
            policy = 'isolated_live_contact_geometry_baseline_v1'
            expected_handler = 'fda151d62063956ecfa8344b91bd55c226658aa7e5f57a3aceb7a95ee17a2954'
            source_path = W/'src/alicia_flexible_grasp_supervisor/src/alicia_flexible_grasp/robot/contact_linear_compensation.py'
            adapter_path = W/'simulation_validation/contact_geometry_baseline_candidate.py'
            manifest_document = json.loads(MANIFEST.read_bytes())
            frozen_sources = manifest_document['canonical_source_sha256']
            for name, path in (('original', source_path), ('adapter', adapter_path)):
                ref = reference(path); baseline_refs[name] = ref
                if frozen_sources.get(str(path)) != ref['sha256']:
                    raise ValueError(name+' baseline source differs from frozen manifest')
            if not isinstance(baseline_config, dict) or not isinstance(baseline_derivation, dict):
                raise ValueError('candidate configuration/derivation absent')
            if (baseline_config.get('policy') != policy or baseline_config.get('enabled') is not True
                    or baseline_config.get('default') != 'off'
                    or baseline_config.get('scope') != dict(qualified_phase=True,virtual_execution=True,task_clock='physics')
                    or not isinstance(graph_configuration, dict)
                    or graph_configuration.get('contact_geometry_baseline_candidate') is not True
                    or baseline_config.get('source') != baseline_refs['original']
                    or baseline_config.get('adapter') != baseline_refs['adapter']):
                raise ValueError('candidate activation/scope/frozen original source binding differs')
            for field in ('production_modified','production_class_modified','physical_parameters_changed',
                    'source_timestamps_changed','trajectory_bytes_changed','zero_derivatives_synthesized',
                    'hardware_deployment_allowed'):
                if baseline_config.get(field) is not False:
                    raise ValueError('candidate configuration invariant missing: '+field)
            if baseline_config.get('completed_reference_provider_unchanged') is not True:
                raise ValueError('original completed reference provider is not retained')
            for key, relative in (('candidate','isolated_contact_linear_handler.py'),
                    ('patch','contact_geometry_baseline.patch'),('derivation','derivation.json')):
                ev = result['evidence'][prefix+relative]
                if baseline_config.get(key) != dict(path=ev['original_path'],sha256=ev['original_sha256']):
                    raise ValueError('candidate '+key+' bytes/reference differ')
            original_module = source_path.read_text(); module_ast = ast.parse(original_module)
            methods = [node for node in ast.walk(module_ast)
                if isinstance(node, ast.FunctionDef) and node.name == '_handle_contact_linear']
            if len(methods) != 1: raise ValueError('original reviewed contact method is not unique')
            method = methods[0]
            original_method = textwrap.dedent(''.join(original_module.splitlines(keepends=True)[method.lineno-1:method.end_lineno]))
            if hashlib.sha256(original_method.encode()).hexdigest() != expected_handler:
                raise ValueError('original reviewed handler bytes differ')
            if baseline_source is None or baseline_patch is None:
                raise ValueError('candidate method/patch bytes absent')
            candidate_method = baseline_source.decode()
            replacements = (
                ('opening, nominal.joint_trajectory.points[0])',
                 "opening, _isolated_contact_geometry_baseline(self, context, nominal, sample, 'physical'))"),
                ('opening, shifted.joint_trajectory.points[0])',
                 "opening, _isolated_contact_geometry_baseline(self, context, shifted, sample, 'wire'))"))
            reconstructed = original_method
            for before, after in replacements:
                if reconstructed.count(before) != 1: raise ValueError('audited baseline argument is not unique')
                reconstructed = reconstructed.replace(before,after)
            if reconstructed != candidate_method:
                raise ValueError('derived method changes more than the two reviewed baseline arguments')
            patch_expected = ''.join(difflib.unified_diff(original_method.splitlines(True),candidate_method.splitlines(True),
                fromfile='original_contact_linear_handler',tofile='isolated_contact_linear_handler')).encode()
            if baseline_patch != patch_expected: raise ValueError('candidate patch is not the exact derived method diff')
            normalized = ast.dump(ast.parse(original_method),include_attributes=False)
            proof = baseline_config.get('proof',{})
            expected_proof = dict(transforms=2,baseline_arguments_only=True,all_other_ast_unchanged=True,
                normalized_ast_sha256=hashlib.sha256(normalized.encode()).hexdigest(),
                original_handler_sha256=expected_handler,trajectory_construction_unchanged=True,original_validators_unchanged=True)
            if (proof != expected_proof or baseline_derivation.get('proof') != expected_proof
                    or baseline_derivation.get('policy') != policy
                    or baseline_derivation.get('original_handler_sha256') != expected_handler
                    or baseline_derivation.get('candidate_handler_sha256') != hashlib.sha256(baseline_source).hexdigest()
                    or baseline_derivation.get('nominal_reference_domain') != 'physical'
                    or baseline_derivation.get('shifted_reference_domain') != 'wire'
                    or baseline_derivation.get('reversible_exact_text') is not True
                    or baseline_derivation.get('production_source_modified') is not False):
                raise ValueError('candidate exact-source/two-argument AST derivation proof differs')
            if (not baseline_rows or [x['index'] for x in baseline_rows] != list(range(1,len(baseline_rows)+1))):
                raise ValueError('candidate audit sequence is absent or incomplete')
            def vector(value):
                return (isinstance(value,(list,tuple)) and len(value)==6
                    and all(type(v) in (int,float) and math.isfinite(v) for v in value))
            def sha(value):
                return isinstance(value,str) and len(value)==64 and all(c in '0123456789abcdef' for c in value)
            groups = collections.defaultdict(lambda: collections.defaultdict(list))
            for entry in baseline_rows:
                row = entry['record']
                if (not isinstance(row,dict) or row.get('schema') != 1 or row.get('policy') != policy
                        or row.get('provider') != '_observation_reference_for_domain'
                        or any(row.get(k) is not False for k in ('trajectory_modified','hold_values_modified',
                            'source_timestamps_changed','execution_authorized'))):
                    raise ValueError('candidate per-call invariant missing or changed')
                if row.get('accepted') is not True: continue
                hold = row.get('hold',{}); domain=row.get('reference_domain')
                if (domain not in ('physical','wire') or row.get('joint_names') != ['Joint%d'%j for j in range(1,7)]
                        or not positive_int(row.get('epoch_ns')) or not row.get('binding_id')
                        or not all(sha(row.get(k)) for k in ('trajectory_sha256','sample_sha256','source_bias_sha256'))
                        or not all(vector(hold.get(k)) for k in ('positions','velocities','accelerations'))
                        or any(v != 0 for k in ('velocities','accelerations') for v in hold[k])
                        or not vector(row.get('first_waypoint_positions')) or not vector(row.get('frozen_source_start'))
                        or row.get('original_start_tolerance_rad') != 1e-9
                        or any(abs(a-b)>1e-9 for a,b in zip(hold['positions'],row['first_waypoint_positions']))
                        or any(abs(a-b)>1e-9 for a,b in zip(hold['positions'],row['frozen_source_start']))):
                    raise ValueError('candidate accepted call lacks unchanged live stationary/start/model/sample evidence')
                key=(row['binding_id'],row['epoch_ns'],row['source_bias_sha256'],row['sample_sha256'])
                groups[key][domain].append(entry)
            planned=[]
            for log in (graph.get('logs',[]) if isinstance(graph,dict) else []):
                args=log.get('args',[])
                if args and str(args[0]).startswith('Contact linear compensation planned:') and len(args)>1:
                    planned.append(dict(source_ns=log.get('now_ns'),evidence=json.loads(args[1])))
            for key, domains in groups.items():
                if not domains.get('physical') or not domains.get('wire'): continue
                matches=[]
                for physical in domains['physical']:
                    for wire in domains['wire']:
                        ph=physical['record']; wr=wire['record']
                        for plan in planned:
                            evidence=plan['evidence']; following=evidence.get('following_reference',{})
                            if (following.get('domain') != 'mapped_physical' or following.get('binding_id') != key[0]
                                    or following.get('source_bias_sha256') != key[2]
                                    or following.get('execution_authorized') is not False
                                    or following.get('future_following_verified') is not False
                                    or not positive_int(plan['source_ns']) or plan['source_ns'] < key[1]
                                    or evidence.get('compensated_trajectory_sha256') != wr['trajectory_sha256']
                                    or not vector(evidence.get('measured_start_positions_rad'))
                                    or not vector(evidence.get('command_start_positions_rad'))
                                    or not vector(following.get('frozen_bias_rad'))): continue
                            if (any(abs(a-b)>1e-9 for a,b in zip(evidence['measured_start_positions_rad'],ph['frozen_source_start']))
                                    or any(abs(a-b)>1e-9 for a,b in zip(evidence['command_start_positions_rad'],wr['frozen_source_start']))
                                    or any(abs((w-p)-b)>1e-12 for w,p,b in zip(wr['frozen_source_start'],ph['frozen_source_start'],following['frozen_bias_rad']))): continue
                            matches.append(dict(physical_audit=physical['index'],wire_audit=wire['index'],
                                planned_source_ns=plan['source_ns'],following_evidence=following,
                                compensated_retimed_trajectory_sha256=wr['trajectory_sha256']))
                if matches:
                    baseline_groups.append(dict(binding_id=key[0],epoch_ns=key[1],source_bias_sha256=key[2],
                        sample_sha256=key[3],matched_original_planning_evidence=matches))
            if not baseline_groups:
                raise ValueError('no accepted physical/wire pair binds the same original model/sample and completed original planning evidence')
        except (KeyError,TypeError,ValueError,AttributeError,OSError) as exc:
            baseline_errors.append(type(exc).__name__+': '+str(exc))
        result.update(contact_geometry_baseline_candidate=dict(configuration=baseline_config,
            derivation=baseline_derivation,audits=baseline_rows,source_refs=baseline_refs,groups=baseline_groups,
            errors=baseline_errors,metadata_replaces_original_closed_plan_or_contacts=False,
            source_binding_scope='same audited model/sample digests, epoch and binding plus original planned following bias/start/wire trajectory; complete sample preimage not separately serialized'))
        check('contact_geometry_baseline_candidate_exercised',not baseline_errors,
            'contact geometry baseline candidate evidence incomplete: '+'; '.join(baseline_errors))

        worker_sealed = bool(isinstance(worker, dict)
            and worker.get('finalization_complete') is True
            and worker.get('finalization_exit_code') == 0
            and worker.get('finalization_failures') == [])
        check('world_worker_finalization_complete', worker_sealed,
            'world worker finalization is missing, incomplete, or contains a component cleanup failure')
        sensor_errors = []; expected_seal = None
        try:
            from simulation_validation.sensor_finalization import (binding as seal_binding,
                FIELDS, SealingWatchdog, completed_child_metrics)
            if (not isinstance(worker, dict) or not isinstance(marker, dict)
                    or not isinstance(sensor_runtime, dict) or not isinstance(sensor_configuration, dict)
                    or not isinstance(sensor_parent, dict) or not isinstance(sensor_request, dict)
                    or not isinstance(sensor_child, dict) or not isinstance(sensor_progress, dict)):
                raise ValueError('required owned sensor sealing records are incomplete')
            run_id = worker.get('run_id'); pid = sensor_runtime.get('pid')
            expected_seal = seal_binding(P, run_id, pid)
            if (marker.get('real_steps') != steps or sensor_progress.get('phase') != 'completed'
                    or sensor_configuration.get('manifest', {}).get('run_id') != run_id
                    or sensor_parent.get('post_step_sealing_contract') != expected_seal
                    or any(sensor_request.get(k) != expected_seal[k] for k in FIELDS)
                    or any(sensor_progress.get(k) != expected_seal[k] for k in FIELDS)
                    or sensor_parent.get('finalization_progress') != sensor_progress):
                raise ValueError('sensor/marker/run/PID/fixed-step/source binding differs')
            # Review original completion clocks. The review's much later real
            # wall time must not invalidate a sealed historical completion.
            SealingWatchdog(expected_seal).check(sensor_progress,
                sensor_progress.get('observed_monotonic_ns'), steps)
            frames = sensor_request.get('frames')
            if (type(frames) is not int or frames <= 0 or sensor_parent.get('frames') != frames
                    or sensor_parent.get('returncode') != 0 or 'failure' not in sensor_parent
                    or sensor_parent['failure'] is not None or 'failure' not in sensor_child
                    or 'shutdown_error' not in sensor_parent or sensor_parent['shutdown_error'] is not None
                    or type(sensor_parent.get('physical_steps')) is not int
                    or sensor_parent['physical_steps'] != 0):
                raise ValueError('owned sensor parent is not cleanly drained')
            final_metrics = completed_child_metrics(sensor_child, sensor_progress, frames)
            retained = worker.get('rgbd_final_metrics')
            if (not isinstance(retained, dict) or retained.get('sensor_process', {}).get('pid') != pid
                    or retained.get('sensor_process', {}).get('frames') != frames
                    or retained.get('sensor_process', {}).get('failure') is not None
                    or retained.get('remote_render') != final_metrics.get('remote_render')):
                raise ValueError('worker final sensor metrics do not bind the owned durable child')
        except (KeyError, TypeError, ValueError, AttributeError, OSError, RuntimeError) as exc:
            sensor_errors.append(type(exc).__name__+': '+str(exc))
        result.update(sensor_sealing_binding=expected_seal, sensor_sealing_errors=sensor_errors,
            sensor_no_progress_supervision='original parent and outer bounded watchdog; completed-work clocks retained, no review-time renewal')
        check('owned_sensor_durable_completion', not sensor_errors,
            'owned sensor durable completion unverified: '+'; '.join(sensor_errors))

        event_bytes = read('production_graph/virtual_execution/events.jsonl', json_data=False, required=True)
        events = []
        if event_bytes is not None:
            try: events = [json.loads(line) for line in event_bytes.splitlines() if line]
            except (ValueError, UnicodeDecodeError) as exc:
                result['parse_errors'].append(dict(path='virtual_execution/events.jsonl', required=True, error=repr(exc)))
        accepted = [x for x in events if x.get('event') == 'action_accepted']
        terminals = [x for x in events if x.get('event') == 'action_terminal']
        actions = []; action_errors = []
        counts = collections.Counter(x.get('goal_id') for x in accepted)
        for action in accepted:
            goal = action.get('goal_id'); matches = [t for t in terminals if t.get('goal_id') == goal]
            end = matches[0] if len(matches) == 1 else None
            okay = bool(isinstance(goal, str) and goal and counts[goal] == 1 and end
                and end.get('state') == 3 and end.get('error_code') == 0
                and positive_int(action.get('start_ns')) and positive_int(end.get('source_ns'))
                and end['source_ns'] >= action['start_ns']
                and positive_int(end.get('actual_mj_step_count'))
                and positive_int(end.get('actual_feedback_stamp_ns'))
                and end['actual_feedback_stamp_ns'] <= end['source_ns'])
            actions.append(dict(goal_id=goal, accepted=action, terminal=end, verified=okay))
            if not okay: action_errors.append(dict(goal_id=goal, terminal_count=len(matches)))
        barrier_configuration = read('production_graph/virtual_execution/configuration.json', required=True)
        barrier_summary = read('production_graph/virtual_execution/results.json', required=True)
        barrier_errors = []; barrier_intervals = []; active_barrier = None; last_suppressed = 0
        for event in events:
            kind = event.get('event')
            if kind not in ('reference_write_barrier_entered', 'reference_write_barrier_left'): continue
            try:
                if kind == 'reference_write_barrier_entered':
                    words = event.get('sdk_position_words')
                    if (active_barrier is not None or not positive_int(event.get('source_ns'))
                            or not positive_int(event.get('retained_write_stamp_ns'))
                            or not 0 <= event['source_ns']-event['retained_write_stamp_ns'] <= 500000000
                            or not isinstance(event.get('binding_id'), str) or not event['binding_id']
                            or event.get('phase') not in (1, 5)
                            or event.get('physical_command_unchanged') is not True
                            or event.get('source_cache_modified') is not False
                            or event.get('candidate_changes_production_scheduling') is not True
                            or not isinstance(words, list) or len(words) != 7
                            or any(type(word) is not int for word in words)
                            or any(not 0 <= word <= 4095 for word in words[:6])
                            or not 0 <= words[6] <= 1000):
                        raise ValueError('entry lacks a valid paired-gate, retained actual SDK word proof')
                    active_barrier = dict(entered=event, baseline_ctrl=None, checked_actual_steps=0)
                else:
                    count = event.get('optional_commits_suppressed')
                    if (active_barrier is None or not positive_int(event.get('source_ns'))
                            or event['source_ns'] < active_barrier['entered']['source_ns']
                            or event.get('retained_write_stamp_ns') != active_barrier['entered']['retained_write_stamp_ns']
                            or type(count) is not int or count < last_suppressed):
                        raise ValueError('exit lacks the same retained actual write or monotonic suppression count')
                    active_barrier.update(left=event, actual_hold_verified=False)
                    barrier_intervals.append(active_barrier); active_barrier = None; last_suppressed = count
            except (KeyError, TypeError, ValueError) as exc:
                barrier_errors.append(str(exc))
        if active_barrier is not None: barrier_errors.append('paired candidate gate remains entered without a retained exit')
        status = barrier_summary.get('status', {}) if isinstance(barrier_summary, dict) else {}
        if (not isinstance(barrier_configuration, dict)
                or barrier_configuration.get('reference_write_barrier_candidate') is not True
                or status.get('reference_write_barrier_candidate') is not True
                or not barrier_intervals or last_suppressed <= 0
                or status.get('optional_same_word_commits_suppressed') != last_suppressed):
            barrier_errors.append('candidate was not enabled and actually exercised with complete entry/exit accounting')
        result.update(reference_write_barrier_intervals=barrier_intervals,
            candidate_evidence_replaces_original_release_checks=False)
        result.update(actions=actions, action_errors=action_errors, actual_task_motion_started=bool(accepted))
        check('actual_actions_confirmed', bool(actions) and all(a['verified'] for a in actions),
            'accepted actions lack unique successful measured terminals or valid source-time order')

        chain = []
        for file in sorted((G/'closure_phase').glob('chain_*.json')):
            row = read(str(file.relative_to(P)), required=True)
            if isinstance(row, dict): chain.append(row)
        arrivals = [x for x in chain if x.get('event') == 'original_observation_endpoint_check' and x.get('passed') is True]
        views = []
        for view in chain:
            if (view.get('event') != 'reached_view_rgbd_resolved' or view.get('resolved') is not True
                    or not positive_int(view.get('source_frame_stamp_ns'))
                    or view.get('source_frame_stamp_ns') != view.get('reference_source_stamp_ns')): continue
            for arrival in arrivals:
                stamp = arrival.get('source_stamp_ns'); delivered = view.get('source_stamp_ns')
                if not positive_int(stamp) or not positive_int(delivered) or stamp > delivered: continue
                eligible = [a['terminal'] for a in actions if a['verified'] and a['terminal']['source_ns'] <= stamp]
                if not eligible: continue
                latest = max(t['source_ns'] for t in eligible)
                if latest < view['source_frame_stamp_ns'] <= delivered:
                    views.append(dict(arrival=arrival, view=view, latest_successful_endpoint_ns=latest)); break
        result.update(chain=chain, original_observation_endpoint_passed=bool(arrivals), fresh_views=views)
        check('actual_arrival_and_new_rgbd', bool(views), 'no reached RGB-D capture later than the relevant actual successful endpoint')

        endpoint = read('production_graph/closure_phase/endpoint_request.json', required=True)
        closed_wire = read('production_graph/closure_phase/closed_plan.bin', json_data=False, required=True)
        closed_wire_ref = dict(path=str(G/'closure_phase/closed_plan.bin'),
            sha256=hashlib.sha256(closed_wire).hexdigest()) if closed_wire is not None else None
        check('closed_plan_wire_integrity', bool(isinstance(endpoint, dict) and closed_wire_ref
            and endpoint.get('plan_wire') == closed_wire_ref),
            'closed plan serialized bytes missing or differ from the endpoint reference')
        audit_rows = []
        for relative in ('production_graph/planning_audit.json', 'production_graph/planning_audit.json.execution'):
            row = read(relative)
            if isinstance(row, dict): audit_rows.append((relative, row))
        matches = [(name, row) for name, row in audit_rows if isinstance(endpoint, dict)
            and row.get('plan_id') == endpoint.get('plan_id')]
        audit_name, audit = matches[0] if matches else (None, {})
        surface = audit.get('multiview_surface', {}); metadata = audit.get('observe_return', {})
        registration = surface.get('latest_registration', {}) if isinstance(surface, dict) else {}
        binding_errors = []
        try:
            if not isinstance(endpoint, dict) or not endpoint.get('plan_id') or not matches:
                raise ValueError('closed plan lacks matching retained planning audit')
            if (audit.get('execution_strategy') != 'observe_return'
                    or audit.get('observation_motion_performed') is not True
                    or metadata.get('phase') != 'observation_contact' or surface.get('active') is not True):
                raise ValueError('matching plan does not record supplemental contact replanning')
            if (not endpoint.get('target_track_id')
                    or endpoint['target_track_id'] != metadata.get('target_track_id')
                    or endpoint['target_track_id'] != surface.get('target_track_id')
                    or not positive_int(audit.get('target_epoch'))
                    or audit.get('target_epoch') != metadata.get('target_epoch')
                    or audit.get('target_epoch') != surface.get('target_epoch')):
                raise ValueError('closed plan, registered surface and observation target identity differ')
            reached = metadata['reached_view']; fused = metadata['fused_source_stamps_ns']
            if (not isinstance(fused, list) or len(fused) < 2 or any(not positive_int(ns) for ns in fused)
                    or fused != surface.get('source_stamps_ns')
                    or not positive_int(surface.get('phase_id')) or not positive_int(reached.get('phase_id'))
                    or surface.get('phase_id') != reached.get('registration_phase_id')
                    or metadata.get('initial_surface_stamp_ns') not in fused
                    or reached.get('source_stamp_ns') not in fused
                    or audit.get('snapshot_stamp_ns') not in fused
                    or registration.get('ok') is not True
                    or registration.get('source_stamp_ns') != audit.get('snapshot_stamp_ns')):
                raise ValueError('same-source multiview registration/replanning binding incomplete')
            if not any(v['arrival'].get('plan_id') == metadata.get('view_plan_id')
                    and v['view'].get('phase_id') == reached.get('phase_id')
                    and v['view'].get('source_frame_stamp_ns') == reached.get('source_stamp_ns') for v in views):
                raise ValueError('registered reached view lacks this observation plan actual arrival/new RGB-D pair')
            # Planning-phase deadlines are intentionally NOT tested against the
            # final closure time. The original planner already admitted them.
            if type(endpoint.get('fused_view_count')) is not int or endpoint['fused_view_count'] < 2:
                raise ValueError('closed plan lacks multiple measured views')
        except (KeyError, TypeError, ValueError, AttributeError) as exc:
            binding_errors.append(str(exc))
        result.update(closure_endpoint=endpoint, planning_audit_path=audit_name,
            registration=registration, chain_binding_errors=binding_errors)
        check('same_plan_registered_replanning_chain', not binding_errors,
            'same-plan/target/view binding incomplete: '+'; '.join(binding_errors))

        world = read('round_00/closure_measurement.json', required=True)
        world_errors = []
        try:
            if (not isinstance(world, dict) or world.get('kind') != 'independent_world_closure_measurement'
                    or world.get('closure_component_verified') is not True
                    or world.get('checked_steps') != steps or not positive_int(world.get('closing_steps'))
                    or result['termination'] != 'SIMULATION_CLOSURE_ENDPOINT_REQUESTED'):
                raise ValueError('actual owner checked-step/closing/contact boundary incomplete')
            if not isinstance(endpoint, dict): raise ValueError('closure endpoint absent')
            ep_evidence = result['evidence']['production_graph/closure_phase/endpoint_request.json']
            if world.get('endpoint_request') != dict(path=ep_evidence['original_path'], sha256=ep_evidence['original_sha256']):
                raise ValueError('world result is not bound to this exact endpoint request')
            from simulation_validation.closure_phase import loaded_opposed_contact
            loaded_opposed_contact(world['final_contact'])
        except (KeyError, TypeError, ValueError, AttributeError) as exc:
            world_errors.append(str(exc))
        result.update(world_closure=world, world_closure_errors=world_errors,
            prediction_results_used_as_world_evidence=False)
        check('actual_world_loaded_closure', not world_errors,
            'world bilateral loaded closure unverified: '+'; '.join(world_errors))

        gripper_handoff_errors=[];gripper_handoff={};gripper_first_step=None;gripper_baseline=None
        gripper_commands=[row for row in events if row.get('event')=='actual_gripper_target_received']
        mapped_successes=[a for a in actions[3:] if a['verified']]
        terminal_before_gripper=None;gripper_command=None;release_coordinate=None;step_ns=None
        try:
            if len(mapped_successes)<2:raise ValueError('actual mapped pregrasp and descent terminals required')
            terminal_before_gripper=mapped_successes[-1]['terminal']
            matches=[e for e in gripper_commands if e['source_ns']>terminal_before_gripper['source_ns']]
            if not matches:raise ValueError('no actual original gripper target after descent terminal')
            gripper_command=min(matches,key=lambda e:e['source_ns'])
            duration=gripper_command['duration_sec'];gap=gripper_command['target_gap_m']
            if (type(duration) not in (int,float) or not math.isfinite(duration) or not 0.<duration<=10.
                    or type(gap) not in (int,float) or not math.isfinite(gap) or not 0.<=gap<=.05):
                raise ValueError('actual bounded gripper raw target is invalid')
            releases=[e for e in events if e.get('event')=='original_gated_coordinate_hold'
                and e.get('phase')==5 and terminal_before_gripper['source_ns']<e['source_ns']<gripper_command['source_ns']]
            if not releases:raise ValueError('descent release coordinate hold before gripper absent')
            release_coordinate=max(releases,key=lambda e:e['source_ns'])
            coordinate_duration=release_coordinate.get('duration_sec')
            if (type(coordinate_duration) not in (int,float) or not math.isfinite(coordinate_duration)
                    or coordinate_duration<=0.):
                raise ValueError('original release coordinate duration invalid')
            timestep=barrier_configuration.get('timestep_sec')
            if type(timestep) not in (int,float) or not math.isfinite(timestep) or timestep<=0.:
                raise ValueError('original virtual controller timestep missing')
            step_ns=round(timestep*1e9)
            if not positive_int(step_ns):raise ValueError('original virtual controller timestep invalid')
            command_types,_=original_message_decoders()
            retained_packets=[]
            for number,publication in enumerate((graph or {}).get('publications',[])):
                if (publication.get('topic')!='/joint_commands' or publication.get('publisher')!='/motion_gateway'
                        or publication.get('type')!='sensor_msgs/JointState'
                        or not terminal_before_gripper['source_ns']<publication.get('delivery_ns',0)<=gripper_command['source_ns']):
                    continue
                raw=bytes.fromhex(publication['bytes'])
                if len(raw)!=publication['payload_bytes'] or hashlib.sha256(raw).hexdigest()!=publication['payload_sha256']:
                    raise ValueError('retained original gripper packet bytes changed')
                message=decode_original_message('joint',raw,command_types)
                if (message.header.frame_id!='motion_gateway'
                        or list(message.name)!=['Joint%d'%i for i in range(1,7)]+['right_finger']
                        or len(message.position)!=7 or message.position[-1]!=gripper_command['target_gap_m']):
                    continue
                if (not 0<message.header.stamp.to_nsec()<=publication['delivery_ns']
                        or any(not math.isfinite(v) for v in message.position)):
                    raise ValueError('retained original gripper packet source/values invalid')
                retained_packets.append(dict(publication_index=number,payload_sha256=publication['payload_sha256'],
                    stamp_ns=message.header.stamp.to_nsec(),publication_ns=publication['delivery_ns'],
                    names=list(message.name),position=list(message.position)))
            gripper_handoff.update(original_gripper_packet_retained=bool(retained_packets),retained_packets=retained_packets,
                raw_packet_coverage='bounded2048 publication ring; absent packet is explicitly incomplete raw coverage, not fabricated')
        except (KeyError,TypeError,ValueError,AttributeError,ImportError,struct.error) as exc:
            gripper_handoff_errors.append(type(exc).__name__+': '+str(exc))

        phases = collections.Counter(); trace_rows = 0; trace_error = None
        trace = P/'round_00/trajectory.jsonl'
        previous_sim_sec = 0.; previous_ctrl = None; barrier_index = 0
        sensor_epoch = sensor_configuration.get('epoch_ns') if isinstance(sensor_configuration, dict) else None
        if trace.is_file():
            try:
                if not positive_int(sensor_epoch): raise ValueError('sensor source epoch unavailable for actual command hold audit')
                with trace.open('rb') as stream:
                    for line in stream:
                        if not line.strip(): continue
                        row = json.loads(line); trace_rows += 1
                        phases[str(row.get('phase', 'unknown'))] += 1
                        sim_sec = row.get('simulation_time_sec'); ctrl = row.get('measurement', {}).get('ctrl')
                        if (type(sim_sec) not in (int,float) or not math.isfinite(sim_sec)
                                or sim_sec <= previous_sim_sec or row.get('run_id') != (worker or {}).get('run_id')):
                            raise ValueError('actual trajectory time/run binding is invalid')
                        command_source = sensor_epoch+round(previous_sim_sec*1e9)
                        while (barrier_index < len(barrier_intervals)
                                and command_source >= barrier_intervals[barrier_index]['left']['source_ns']):
                            barrier_index += 1
                        if barrier_index < len(barrier_intervals):
                            interval = barrier_intervals[barrier_index]
                            if interval['entered']['source_ns'] <= command_source < interval['left']['source_ns']:
                                if (not isinstance(ctrl, list) or len(ctrl) != 8
                                        or any(type(v) not in (int,float) or not math.isfinite(v) for v in ctrl)):
                                    raise ValueError('candidate held command lacks all actual actuator controls')
                                if interval['baseline_ctrl'] is None:
                                    if previous_ctrl is None or previous_ctrl != ctrl:
                                        raise ValueError('candidate entry changed a real actuator command')
                                    interval['baseline_ctrl'] = list(ctrl)
                                if ctrl != interval['baseline_ctrl']:
                                    raise ValueError('an arm or gripper actuator command changed while paired candidate gate held')
                                interval['checked_actual_steps'] += 1
                        if (not gripper_handoff_errors and gripper_first_step is None
                                and command_source>=gripper_command['source_ns']+step_ns):
                            if gripper_baseline is None:
                                if not isinstance(previous_ctrl,list) or len(previous_ctrl)!=8:
                                    raise ValueError('gripper handoff lacks prior actual owner control')
                                gripper_baseline=list(previous_ctrl)
                            if (not isinstance(ctrl,list) or len(ctrl)!=8
                                    or any(type(v) not in (int,float) or not math.isfinite(v) for v in ctrl)):
                                raise ValueError('gripper handoff lacks finite current actual owner control')
                            if ctrl[6:]!=gripper_baseline[6:]:
                                arm_elapsed=(command_source-release_coordinate['source_ns']-step_ns)/1e9
                                finger_elapsed=(command_source-gripper_command['source_ns']-step_ns)/1e9
                                if (ctrl[:6]!=gripper_baseline[:6] or arm_elapsed<release_coordinate['duration_sec']
                                        or finger_elapsed<0. or finger_elapsed>gripper_command['duration_sec']):
                                    raise ValueError('actual gripper handoff changed retained arm or opened premature coordinate')
                                gripper_first_step=dict(real_mj_step_calls=row['real_mj_step_calls'],
                                    source_ns=command_source,ctrl=list(ctrl),previous_ctrl=gripper_baseline,
                                    arm_coordinate_elapsed_sec=arm_elapsed,gripper_elapsed_sec=finger_elapsed,
                                    arm_coordinate_duration_sec=release_coordinate['duration_sec'])
                        previous_sim_sec = sim_sec; previous_ctrl = ctrl
                result['trajectory'] = reference(trace)
            except (OSError, ValueError, UnicodeDecodeError) as exc: trace_error = repr(exc)
        else: trace_error = 'actual world trajectory absent'
        result.update(phase_counts=dict(phases), trajectory_rows=trace_rows, trajectory_error=trace_error)
        if gripper_first_step is None:
            gripper_handoff_errors.append('no actual post-descent gripper actuator change observed')
        gripper_handoff.update(accepted_gripper_command_events=gripper_commands,preceding_descent_terminal=terminal_before_gripper,
            release_coordinate=release_coordinate,first_actual_gripper_step=gripper_first_step,
            errors=gripper_handoff_errors,component_passed=not gripper_handoff_errors and trace_error is None,
            scope='validated command events and first actual owner actuator change; retained raw packets verified separately; not loaded-contact success')
        result['gripper_control_handoff']=gripper_handoff
        check('actual_gripper_clock_handoff',not gripper_handoff_errors and trace_error is None,
            'gripper command-event/independent coordinate-clock owner handoff incomplete: '+'; '.join(gripper_handoff_errors))
        for interval in barrier_intervals:
            interval['actual_hold_verified'] = (interval['checked_actual_steps'] > 0 and trace_error is None
                and positive_int(sensor_epoch) and interval['left']['source_ns'] <= sensor_epoch+round(previous_sim_sec*1e9))
        if not barrier_intervals or not all(v['actual_hold_verified'] for v in barrier_intervals):
            barrier_errors.append('actual owner trajectory does not verify every entered/exited candidate hold')
        result['reference_write_barrier_errors'] = barrier_errors
        check('paired_reference_write_barrier_exercised', not barrier_errors,
            'isolated candidate execution evidence incomplete: '+'; '.join(barrier_errors))
        no_lift = bool(not trace_error and trace_rows == steps and not phases.get('LIFT_OBJECT')
            and not phases.get('unknown')
            and isinstance(world, dict) and world.get('lift_tested') is False and world.get('lift_success') is None
            and isinstance(endpoint, dict) and endpoint.get('lift_tested') is False and endpoint.get('lift_success') is None
            and endpoint.get('original_production_success') is False and endpoint.get('real_tactile_claim') is False
            and endpoint.get('original_task_terminal_state') == 'HOLDING'
            and endpoint.get('full_task_success') is None)
        result.update(lift_tested=False if no_lift else None, lift_success=None,
            closure_completed=not world_errors)
        check('no_lift_actual_owner_boundary', no_lift, 'no-lift owner/endpoint/trajectory evidence incomplete')
        graph_ok = bool(isinstance(graph, dict) and not graph.get('background_failures')
            and not result['graph_failure'] and not result['graph_parent_failure']
            and not result['graph_child_failure'])
        check('graph_completed_without_transport_failure', graph_ok, 'graph final result absent or an original graph/transport failure remains')

        clock_errors=[]
        try:
            clock_plan_ref=reference(C/'gripper_clock_plan_r1247/criteria.json')
            axis_plan_ref=reference(C/'gripper_clock_plan_r1247/axis_handoff/criteria.json')
            clock_checks_ref=reference(C/'gripper_clock_checks_r1248/results.json')
            clock_plan=json.loads(checked_path(clock_plan_ref).read_bytes())
            axis_plan=json.loads(checked_path(axis_plan_ref).read_bytes())
            clock_checks=json.loads(checked_path(clock_checks_ref).read_bytes())
            launch=json.loads((C/'gpu_render_task_r1251/criteria.json').read_bytes())
            old_source_ref=reference(C/'source_manifest_r1231.json')
            old_sources=json.loads(checked_path(old_source_ref).read_bytes())['canonical_source_sha256']
            current_sources=json.loads(MANIFEST.read_bytes())['canonical_source_sha256']
            current_execution=(W/'simulation_validation/virtual_execution.py').read_text()
            previous_execution=checked_path(clock_plan['original_source']).read_text()
            coordinate_path=W/'simulation_validation/gated_reference_coordinate.py'
            current_coordinate=coordinate_path.read_text()
            previous_coordinate=checked_path(axis_plan['old_source']).read_text()
            def outside_step(text):
                tree=ast.parse(text)
                klass=next(n for n in tree.body if isinstance(n,ast.ClassDef) and n.name=='GatedReferenceCoordinate')
                klass.body=[n for n in klass.body if not isinstance(n,ast.FunctionDef) or n.name!='check_step']
                return ast.dump(tree)
            expected_changed={str(W/'simulation_validation'/n) for n in ('virtual_execution.py','gated_reference_coordinate.py')}
            expected_added={str(W/'simulation_validation'/'test_gated_gripper_handoff.py')}
            if (clock_checks.get('all_passed') is not True or clock_checks.get('source_manifest')!=manifest
                    or clock_checks.get('plan')!=clock_plan_ref or clock_checks.get('exact_collected_test_coverage') is not True
                    or clock_checks.get('expected_total_cases')!=clock_checks.get('total_cases')
                    or not positive_int(clock_checks.get('total_cases'))
                    or clock_checks.get('physical_task_entries')!=0
                    or clock_checks.get('simulation_phase_success') is not False
                    or set(clock_checks.get('changed_sources',[]))!=expected_changed
                    or set(clock_checks.get('added_sources',[]))!=expected_added
                    or clock_plan.get('source_manifest')!=old_source_ref or axis_plan.get('parent')!=clock_plan_ref
                    or clock_plan['original_source']['sha256']!=old_sources[str(W/'simulation_validation/virtual_execution.py')]
                    or axis_plan['old_source']['sha256']!=old_sources[str(coordinate_path)]
                    or current_execution.count('gripper_elapsed')!=4
                    or current_execution.replace('gripper_elapsed','elapsed')!=previous_execution
                    or outside_step(current_coordinate)!=outside_step(previous_coordinate)
                    or set(current_sources)-set(old_sources)!=expected_added
                    or {p for p in old_sources if old_sources[p]!=current_sources[p]}!=expected_changed
                    or launch.get('gripper_clock_plan')!=clock_plan_ref or launch.get('gripper_clock_checks')!=clock_checks_ref
                    or launch.get('gripper_axis_handoff_plan')!=axis_plan_ref):
                raise ValueError('declared clock/axis source correction or actual run binding differs')
        except (OSError,KeyError,TypeError,ValueError,AttributeError) as exc:
            clock_errors.append(type(exc).__name__+': '+str(exc))
        result['gripper_clock_source_correction']=dict(errors=clock_errors,source_bound=not clock_errors,
            actual_R1242_first_failure='local elapsed alias',axis_findings_scope='adjacent source-backed component control; not second observed R1242 failure',
            no_gates_removed=True,physical_success_inferred_from_tests=False)
        check('gripper_clock_correction_source_binding',not clock_errors,
            'gripper interpolation-clock source correction binding incomplete: '+'; '.join(clock_errors))

        # New R1254 prerequisites are independent of every physical predicate above.
        speed_errors = []; speed_parameters = {}; runtime_constraints = {}
        actual_config = read('configuration_criteria.json', required=True)
        graph_config = read('production_graph/configuration_criteria.json', required=True)
        execution_config = read('production_graph/virtual_execution/configuration.json', required=True)
        parameter_path = C/'simulation_speed_parameters_r1192/derived_parameters.json'
        try:
            parameter_ref = reference(parameter_path)
            document = json.loads(checked_path(parameter_ref).read_bytes())
            baseline_ref = reference(C/'measured_contact_policy_r370/derived_parameters.json')
            baseline = json.loads(checked_path(baseline_ref).read_bytes())['parameters']
            speed_parameters = document['parameters']
            changes = {'/robot/strict_execution_velocity_scaling': (.2, .4)}
            changes.update({('/robot/strict_execution_joint_velocity_limits_rad_s/'+name): (.02, .04)
                for name in ('Joint3', 'Joint4', 'Joint6')})
            changed = {key for key in set(baseline)|set(speed_parameters)
                if key not in baseline or key not in speed_parameters or baseline[key] != speed_parameters[key]}
            if (changed != set(changes) or any((baseline[key], speed_parameters[key]) != values
                    for key,values in changes.items())
                    or document['simulation_derivation']['policy'] != 'arm_main_speed_2x_v1'
                    or document['simulation_derivation']['baseline'] != baseline_ref
                    or document['simulation_derivation']['production_configuration_changed'] is not False):
                raise ValueError('speed record is not exactly the four declared parameter changes')
            if (actual_config.get('production_graph_config') != parameter_ref
                    or graph_config.get('parameter_record') != parameter_ref
                    or graph_config.get('graph_source_speed_profiles') is not True):
                raise ValueError('actual worker/graph parameter source or speed-profile binding differs')
            delta = graph_config['process_local_delta']
            if any(key == '/robot' or key.startswith('/robot/strict_execution')
                    or key == '/alicia_controller' or key.startswith('/alicia_controller/constraints')
                    for key in delta):
                raise ValueError('runtime delta overwrites frozen speed or controller constraint parameters')
            names = ['Joint%d'%i for i in range(1,7)]
            expected_limits = {name:min(speed_parameters['/robot/strict_execution_max_joint_velocity_rad_s'],
                speed_parameters.get('/robot/strict_execution_joint_velocity_limits_rad_s/'+name,
                    speed_parameters['/robot/strict_execution_max_joint_velocity_rad_s'])) for name in names}
            runtime_constraints = {name:{field:speed_parameters['/alicia_controller/constraints/'+name+'/'+field]
                for field in ('trajectory','goal')} for name in names}
            runtime_constraints.update({field:speed_parameters['/alicia_controller/constraints/'+field]
                for field in ('goal_time','stopped_velocity_tolerance')})
            if (execution_config.get('speed_limits_rad_s') != expected_limits
                    or execution_config.get('constraints') != runtime_constraints):
                raise ValueError('actual virtual executor speed limits or raw controller constraints differ')
            result['simulation_speed_parameters'] = dict(parameter_record=parameter_ref,
                baseline=baseline_ref, changed_parameters={key:dict(before=a,after=b) for key,(a,b) in changes.items()},
                all_other_parameters_unchanged=True, actual_speed_limits_rad_s=expected_limits,
                original_controller_speed=False, simulation_higher_limits=True,
                uniform_all_stage_speedup_claimed=False, measured_task_speedup=None)
        except (OSError,KeyError,TypeError,ValueError,AttributeError) as exc:
            speed_errors.append(type(exc).__name__+': '+str(exc))
        result['simulation_speed_parameter_errors'] = speed_errors
        check('actual_new_speed_parameter_binding', not speed_errors,
            'new speed source/runtime parameter binding incomplete: '+'; '.join(speed_errors))

        qualification_errors = []
        try:
            qroot = C/'simulation_speed_requalification_r1194'
            review_ref = reference(qroot/'results.json')
            qreview = json.loads(checked_path(review_ref).read_bytes())
            qref = reference(qroot/'qualification/qualification.json')
            q = json.loads(checked_path(qref).read_bytes())
            seal_ref = reference(qroot/'qualification/accepted_phase_qualification.json')
            seal = json.loads(checked_path(seal_ref).read_bytes())
            qiso = json.loads(checked_path(seal['isolation_result']).read_bytes())
            checked_path(seal['command'])
            if (qreview.get('accepted') is not True or qreview.get('fresh_case_count') != 7
                    or qreview.get('historical_model_reference_count') != 31 or qreview.get('all_38_fresh') is not False
                    or qreview.get('parameter_record') != reference(parameter_path)
                    or qreview.get('source_manifest') != reference(C/'source_manifest_r1193.json')
                    or qiso.get('source_manifest_sha256') != reference(C/'source_manifest_r1193.json')['sha256']
                    or qreview.get('qualification') != qref or qreview.get('accepted_qualification') != seal_ref
                    or seal.get('kind') != 'simulation_closure_phase_acceptance' or seal.get('qualification') != qref
                    or qiso.get('passed') is not True or qiso.get('returncode') != 0
                    or q.get('qualified') is not True or not q.get('checks') or not all(q['checks'].values())
                    or [r.get('role') for r in q.get('cases',[])] != ['positive','repeat','collision_negative','contact_negative']
                    or [r.get('role') for r in q.get('protocol_negatives',[])] != ['stale','future','source_invalid']
                    or q['binding']['parameter_sha256'] != reference(parameter_path)['sha256']
                    or q['binding'].get('contact_reference_policy') != 'source_following_contact_closure_v1'):
                raise ValueError('retained seven-case speed qualification identity or accepted envelope differs')
            q_old_sources=json.loads((C/'source_manifest_r1193.json').read_bytes())['canonical_source_sha256']
            q_current_sources=json.loads(MANIFEST.read_bytes())['canonical_source_sha256']
            q_manifest_sources=[];q_external_inputs=[]
            if len(q['binding']['sources'])!=43:
                raise ValueError('retained qualification must bind exactly 43 source/input references')
            for path,sha256 in q['binding']['sources'].items():
                if reference(path)['sha256'] != sha256: raise ValueError('retained qualification dependency changed: '+path)
                if path in q_old_sources or path in q_current_sources:
                    if not q_old_sources.get(path)==q_current_sources.get(path)==sha256:
                        raise ValueError('retained qualification executable source changed: '+path)
                    q_manifest_sources.append(path)
                else:q_external_inputs.append(path)
            boundary = read('production_graph/twin_boundary/configuration.json', required=True)
            closure_config = read('production_graph/closure_phase/configuration.json', required=True)
            evaluator = boundary['evaluator']
            if (actual_config.get('closure_phase_qualification') != seal_ref
                    or graph_config.get('closure_phase_qualification') != seal_ref
                    or closure_config.get('qualification') != seal_ref
                    or evaluator.get('phase_qualification') != seal_ref
                    or evaluator.get('phase_qualified') is not True or evaluator.get('binding') != q['binding']
                    or evaluator.get('qualified_for_gate') is not False
                    or evaluator.get('hardware_connected') is not False):
                raise ValueError('actual evaluator/graph/worker did not bind the retained speed qualification')
            result['speed_requalification'] = dict(review=review_ref, qualification=qref, accepted_qualification=seal_ref,
                fresh_case_count=0, retained_qualification_case_count=7, qualification_reexecuted=False,
                retained_qualification_source_manifest=reference(C/'source_manifest_r1193.json'),
                current_runtime_source_manifest=manifest, historical_model_reference_count=31, all_38_fresh=False,
                retained_source_input_count=43,unchanged_manifest_sources=sorted(q_manifest_sources),
                unchanged_external_inputs=sorted(q_external_inputs),
                actual_evaluator_binding=evaluator['binding'], historical_cases_qualify_new_speed=False)
        except (OSError,KeyError,TypeError,ValueError,AttributeError) as exc:
            qualification_errors.append(type(exc).__name__+': '+str(exc))
        result['speed_requalification_errors'] = qualification_errors
        check('retained_speed_qualification_actual_binding', not qualification_errors,
            'retained qualification/runtime binding incomplete: '+'; '.join(qualification_errors))

        tolerance_errors = []; tolerance_rows = []
        try:
            prefix = 'production_graph/contact_linear_tolerance_candidate/'
            cfg = read(prefix+'configuration.json', required=True)
            derivative = read(prefix+'isolated_contact_linear_action_goal.py', json_data=False, required=True)
            patch = read(prefix+'contact_linear_tolerance.patch', json_data=False, required=True)
            policy = 'isolated_contact_linear_native_path_intersection_v1'
            producer = W/'src/alicia_flexible_grasp_supervisor/src/alicia_flexible_grasp/robot/contact_linear_reference.py'
            native = W/'src/real-arm/alicia_d_driver/include/alicia_d_driver/physical_reference_transport.hpp'
            adapter = W/'simulation_validation/contact_linear_tolerance_candidate.py'
            source_paths = (producer,native,producer.with_name('observation_tracking_contract.py'))
            frozen = json.loads(MANIFEST.read_bytes())['canonical_source_sha256']
            for path in (*source_paths,adapter):
                if frozen.get(str(path)) != reference(path)['sha256']: raise ValueError('tolerance frozen source changed')
            if (actual_config.get('contact_linear_tolerance_candidate') is not True
                    or graph_config.get('contact_linear_tolerance_candidate') is not True
                    or cfg.get('policy') != policy or cfg.get('enabled') is not True or cfg.get('default') != 'off'
                    or cfg.get('scope') != dict(qualified_phase=True,virtual_execution=True,task_clock='physics')
                    or cfg.get('sources') != [reference(path) for path in source_paths]
                    or cfg.get('adapter') != reference(adapter) or cfg.get('native_path_cap_rad') != .09):
                raise ValueError('tolerance activation/scope/source binding differs')
            for field in ('production_modified','physical_parameters_changed','native_receiver_modified',
                    'non_path_goal_fields_modified','trajectory_modified','source_timestamps_changed','hardware_deployment_allowed'):
                if cfg.get(field) is not False: raise ValueError('tolerance invariant '+field)
            raw = producer.read_text()
            nodes = [n for n in ast.parse(raw).body if isinstance(n,ast.FunctionDef) and n.name=='bound_contact_linear_action_goal']
            if len(nodes) != 1: raise ValueError('original tolerance producer not unique')
            node = nodes[0]; original = textwrap.dedent(''.join(raw.splitlines(True)[node.lineno-1:node.end_lineno]))
            old = "position=_positive(row.get('trajectory'),'PATH')"
            new = "position=min(_positive(row.get('trajectory'),'PATH'), 0.09)"
            expected = original.replace(old,new)
            if (original.count(old) != 1 or derivative != expected.encode()
                    or cfg.get('original_handler_sha256') != hashlib.sha256(original.encode()).hexdigest()
                    or cfg.get('derivative_handler_sha256') != hashlib.sha256(derivative).hexdigest()):
                raise ValueError('tolerance derivative is not exactly the reviewed single-expression intersection')
            expected_patch = ''.join(difflib.unified_diff(original.splitlines(True),expected.splitlines(True),
                fromfile='original_contact_linear_action_goal',tofile='isolated_contact_linear_action_goal')).encode()
            if patch != expected_patch: raise ValueError('tolerance derivative patch differs')
            for key,name in (('candidate','isolated_contact_linear_action_goal.py'),('patch','contact_linear_tolerance.patch')):
                if cfg[key] != reference(G/'contact_linear_tolerance_candidate'/name): raise ValueError('tolerance artifact reference differs')
            paths = sorted((G/'contact_linear_tolerance_candidate').glob('[0-9][0-9][0-9][0-9][0-9][0-9].json'))
            if not paths or [int(p.stem) for p in paths] != list(range(1,len(paths)+1)):
                raise ValueError('tolerance invocation sequence absent/incomplete; descent not established')
            for path in paths:
                row = read(str(path.relative_to(P)), required=True); tolerance_rows.append(row)
                configured = row['configured_path_position_tolerance_rad']; selected = row['selected_path_position_tolerance_rad']
                if (row.get('policy') != policy or row.get('accepted') is not True
                        or row.get('reference_domain') not in ('wire','physical')
                        or row.get('joint_names') != ['Joint%d'%i for i in range(1,7)]
                        or not isinstance(configured,list) or not isinstance(selected,list) or len(configured)!=6 or len(selected)!=6
                        or any(type(v) not in (int,float) or not math.isfinite(v) or v<=0 for v in configured+selected)
                        or configured != [runtime_constraints[n]['trajectory'] for n in row['joint_names']]
                        or selected != [min(v,.09) for v in configured]
                        or row.get('raw_controller_constraints_sha256') != digest(runtime_constraints)
                        or row.get('native_path_cap_rad') != .09 or row.get('native_source_sha256') != reference(native)['sha256']
                        or row.get('derivative_handler_sha256') != cfg['derivative_handler_sha256']
                        or any(row.get(k) is not False for k in ('raw_configuration_modified','original_audit_modified',
                            'trajectory_modified','source_timestamps_changed','execution_authorized','hardware_deployment_allowed'))):
                    raise ValueError('actual tolerance selected limits/raw snapshot/invariants differ')
                for field in ('trajectory_sha256','original_audit_sha256'):
                    value=row.get(field)
                    if not isinstance(value,str) or len(value)!=64 or any(c not in '0123456789abcdef' for c in value):
                        raise ValueError('tolerance call lacks original proof/trajectory identity')
            if {row['reference_domain'] for row in tolerance_rows} != {'wire','physical'}:
                raise ValueError('tolerance actual wire and physical calls not both retained')
        except (OSError,KeyError,TypeError,ValueError,AttributeError) as exc:
            tolerance_errors.append(type(exc).__name__+': '+str(exc))
        result['contact_linear_tolerance_candidate'] = dict(calls=len(tolerance_rows), errors=tolerance_errors,
            complete=not tolerance_errors, missing_calls_are_incomplete=True, actual_motion_required_separately=True)
        check('actual_contact_tolerance_intersection', not tolerance_errors,
            'tolerance candidate activation or invocation proof incomplete: '+'; '.join(tolerance_errors))

        # Capture-index recovery is an input contrast, never a view-admission gate.
        fault_errors = []; receipt_errors = []; fault_rows = []; fault_config = {}
        fault_report = dict(active_until_frame=450, previous_active_until_frame=900,
            schedule_depends_only_on_capture_index=True, restored_depth_is_qualification=False,
            original_new_view_qualification_required=True, full_task_success_from_recovery=False,
            unchanged_required_checks=['actual_arrival_and_new_rgbd',
                'same_plan_registered_replanning_chain', 'actual_actions_confirmed'])
        try:
            plan_path = C/'transient_depth_speed_plan_r1181/criteria.json'
            fault_path = C/'transient_depth_speed_plan_r1181/fault.json'
            old_path = C/'transient_depth_plan_r912/fault.json'
            checks_path = C/'transient_depth_checks_r1182/results.json'
            plan = json.loads(plan_path.read_bytes()); fault_ref = reference(fault_path)
            fault_config = json.loads(fault_path.read_bytes()); old = json.loads(old_path.read_bytes())
            changed = {k for k in set(old)|set(fault_config) if old.get(k) != fault_config.get(k)}
            checks = json.loads(checks_path.read_bytes())
            boundary = json.loads(checked_path(checks['boundary']).read_bytes())
            # The unchanged fault fixture was actually executed under R1170.
            # Prove precise reuse across the speed, ARM and QUIESCE changes;
            # do not relabel the old check as a current execution.
            fault_source_ref = reference(C/'source_manifest_r1170.json')
            old_sources = json.loads(checked_path(fault_source_ref).read_bytes())['canonical_source_sha256']
            frozen = json.loads(MANIFEST.read_bytes())['canonical_source_sha256']
            speed_only_sources = {str(W/'simulation_validation'/name) for name in (
                'simulation_parameter_record.py','main_motion_speed_diagnostic.py',
                'test_simulation_speed_record.py','test_main_motion_speed_diagnostic.py')}
            speed_sources=json.loads((C/'source_manifest_r1193.json').read_bytes())['canonical_source_sha256']
            arm_source_ref=reference(C/'source_manifest_r1207c.json')
            arm_sources=json.loads(checked_path(arm_source_ref).read_bytes())['canonical_source_sha256']
            expected_changed={str(W/'simulation_validation'/n) for n in ('virtual_execution.py','a_physics_run.py','a_physics_worker.py','production_sensor_graph.py')}
            expected_added={str(W/'simulation_validation'/n) for n in ('arm_write_barrier_candidate.py','arm_write_barrier_native_fixture.py','test_arm_write_barrier.py','test_arm_write_barrier_wiring.py','test_arm_write_barrier_additional.py')}
            candidate_checks=json.loads((C/'arm_write_barrier_checks_r1207c/results.json').read_bytes())
            quiesce_changed={str(W/'simulation_validation'/n) for n in ('a_physics_run.py','a_physics_worker.py','production_sensor_graph.py')}
            quiesce_added={str(W/'simulation_validation'/n) for n in ('quiesce_idle_drain_candidate.py','quiesce_idle_drain_native_fixture.py','test_quiesce_idle_drain.py','test_quiesce_idle_drain_wiring.py')}
            quiesce_checks=json.loads((C/'quiesce_idle_drain_checks_r1219b/results.json').read_bytes())
            quiesce_source_ref=reference(C/'source_manifest_r1219.json')
            quiesce_sources=json.loads(checked_path(quiesce_source_ref).read_bytes())['canonical_source_sha256']
            render_changed={str(W/'simulation_validation'/n) for n in ('render_wire_v2.py','render_broker.py')}
            render_added={str(W/'simulation_validation'/n) for n in ('test_render_functional_30s.py','test_render_30s_connection.py')}
            render_checks=json.loads((C/'render_functional_checks_r1231/results.json').read_bytes())
            render_source_ref=reference(C/'source_manifest_r1231.json')
            render_sources=json.loads(checked_path(render_source_ref).read_bytes())['canonical_source_sha256']
            gripper_changed={str(W/'simulation_validation'/n) for n in ('virtual_execution.py','gated_reference_coordinate.py')}
            gripper_added={str(W/'simulation_validation'/'test_gated_gripper_handoff.py')}
            gripper_checks=json.loads((C/'gripper_clock_checks_r1248/results.json').read_bytes())
            if (set(old_sources)!=set(speed_sources)
                    or {p for p in old_sources if old_sources[p]!=speed_sources[p]}!=speed_only_sources
                    or not set(speed_sources)<=set(arm_sources)
                    or set(arm_sources)-set(speed_sources)!=expected_added
                    or {p for p in speed_sources if speed_sources[p]!=arm_sources[p]}!=expected_changed
                    or candidate_checks.get('all_passed') is not True
                    or candidate_checks.get('source_manifest')!=arm_source_ref
                    or set(candidate_checks.get('changed_sources',[]))!=expected_changed
                    or set(candidate_checks.get('added_sources',[]))!=expected_added
                    or not set(arm_sources)<=set(quiesce_sources)
                    or set(quiesce_sources)-set(arm_sources)!=quiesce_added
                    or {p for p in arm_sources if arm_sources[p]!=quiesce_sources[p]}!=quiesce_changed
                    or quiesce_checks.get('all_passed') is not True
                    or quiesce_checks.get('source_manifest')!=quiesce_source_ref
                    or set(quiesce_checks.get('changed_sources',[]))!=quiesce_changed
                    or set(quiesce_checks.get('added_sources',[]))!=quiesce_added
                    or not set(quiesce_sources)<=set(render_sources)
                    or set(render_sources)-set(quiesce_sources)!=render_added
                    or {p for p in quiesce_sources if quiesce_sources[p]!=render_sources[p]}!=render_changed
                    or render_checks.get('all_passed') is not True
                    or render_checks.get('source_manifest')!=render_source_ref
                    or set(render_checks.get('changed_sources',[]))!=render_changed
                    or set(render_checks.get('added_sources',[]))!=render_added
                    or not set(render_sources)<=set(frozen)
                    or set(frozen)-set(render_sources)!=gripper_added
                    or {p for p in render_sources if render_sources[p]!=frozen[p]}!=gripper_changed
                    or gripper_checks.get('all_passed') is not True
                    or gripper_checks.get('source_manifest')!=manifest
                    or set(gripper_checks.get('changed_sources',[]))!=gripper_changed
                    or set(gripper_checks.get('added_sources',[]))!=gripper_added):
                raise ValueError('declared speed/ARM/QUIESCE/render/gripper-clock source transitions differ')
            fault_import_audits = sorted(checked_path(checks['boundary']).parent.glob('imports.*.json'))
            if not fault_import_audits or len(fault_import_audits) != checks['isolation']['imported_source_audits']:
                raise ValueError('retained fault fixture import audits are incomplete')
            dependency_refs = {}
            for audit_path in fault_import_audits:
                audit = json.loads(audit_path.read_bytes())
                if audit.get('complete') is not True or audit.get('violations'):
                    raise ValueError('retained fault fixture import audit did not pass')
                for row in audit['sources']:
                    if row['category'] == 'project':
                        current = reference(row['path'])
                        if not old_sources.get(row['path']) == frozen.get(row['path']) == row['sha256'] == current['sha256']:
                            raise ValueError('retained fault fixture dependency changed: '+row['path'])
                        dependency_refs[row['path']] = current
            launch_path = C/'gpu_render_task_r1251/criteria.json'
            launch = json.loads(launch_path.read_bytes())
            render_session = json.loads((RENDER/'session.json').read_bytes())
            cfg = read('sensor_fault/configuration.json', required=True)
            implementation = reference(W/'simulation_validation/sensor_fault.py')
            expected_scene = 'box40x30x12p5_transient_drop_first450frames_initial50mm'
            if (set(old) != set(fault_config) or changed != {'active_until_frame'}
                    or type(old['active_until_frame']) is not int or old['active_until_frame'] != 900
                    or type(fault_config['active_until_frame']) is not int or fault_config['active_until_frame'] != 450
                    or plan.get('only_new_factor') != dict(field='active_until_frame',before=900,after=450)
                    or plan.get('previous_fault') != reference(old_path) or plan.get('fault') != fault_ref
                    or plan.get('source_manifest') != fault_source_ref or plan.get('camera_hz') != 15.
                    or plan.get('maximum_complete_task_entries') != 1 or plan.get('automatic_retry') is not False
                    or plan.get('schedule_depends_only_on_capture_index') is not True
                    or plan.get('algorithm_phase_or_object_truth_not_used') is not True
                    or launch.get('transient_depth_plan') != reference(plan_path)
                    or launch.get('transient_checks') != reference(checks_path)
                    or launch.get('fault_configuration') != fault_ref or launch.get('source_manifest') != manifest
                    or launch.get('scene_case') != expected_scene or render_session.get('scene_case') != expected_scene
                    or actual_config.get('sensor_fault') != fault_ref or actual_config.get('closure_sensor_stress') is not True
                    or actual_config.get('sensor_capture_hz') != 15. or sensor_configuration.get('sample_hz') != 15.
                    or sensor_configuration.get('sensor_fault') != fault_ref
                    or cfg.get('configuration_source') != fault_ref or cfg.get('configuration') != fault_config
                    or cfg.get('implementation') != implementation or cfg.get('timestamps_preserved') is not True
                    or cfg.get('original_stream') != '../public_sensor_stream'
                    or cfg.get('derived_stream') != '../derived_sensor_stream'):
                raise ValueError('fault contrast/source/actual configuration or first450 scene binding differs')
            if (frozen.get(implementation['path']) != implementation['sha256']
                    or checks.get('all_passed') is not True or checks.get('source_unchanged') is not True
                    or checks.get('physical_steps') != 0 or checks['isolation'].get('passed') is not True
                    or checks['isolation'].get('source_manifest_sha256') != fault_source_ref['sha256']
                    or boundary.get('all_passed') is not True or boundary.get('case_count') != 7
                    or [r['frame_index'] for r in boundary['cases']] != [0,299,300,449,450,759,849]
                    or boundary.get('algorithm_qualification_claim') is not False
                    or boundary.get('full_task_success') is not False):
                raise ValueError('source-bound seven-frame input contrast evidence incomplete')
            for metrics in (sensor_child['final_metrics'],worker['rgbd_final_metrics']):
                recorded = metrics['sensor_fault']
                if (recorded.get('configuration') != fault_config or recorded.get('calibrated') is not False
                        or recorded.get('object_truth_used') is not False):
                    raise ValueError('actual final sensor fault metrics differ')
            fault_report.update(plan=reference(plan_path),configuration=fault_ref,previous_configuration=reference(old_path),
                boundary_checks=reference(checks_path),launcher=reference(launch_path),scene_case=expected_scene,
                historical_fixture_source_manifest=fault_source_ref,current_source_manifest=manifest,
                historical_fixture_reexecuted=False,
                declared_source_changes=sorted(speed_only_sources|expected_changed|quiesce_changed|render_changed|gripper_changed),
                declared_source_additions=sorted(expected_added|quiesce_added|render_added|gripper_added),
                retained_arm_source_manifest=arm_source_ref,retained_quiesce_source_manifest=quiesce_source_ref,retained_render_source_manifest=render_source_ref,
                unchanged_fixture_dependencies=list(dependency_refs.values()),
                retained_fixture_import_audits=[reference(path) for path in fault_import_audits],
                only_configuration_change=sorted(changed))
        except (OSError,KeyError,TypeError,ValueError,AttributeError) as exc:
            fault_errors.append(type(exc).__name__+': '+str(exc))
        check('actual_transient_depth_single_factor_binding', not fault_errors,
            'transient depth configuration binding incomplete: '+'; '.join(fault_errors))
        try:
            raw = read('sensor_fault/events.jsonl', json_data=False, required=True)
            fault_rows = [json.loads(line) for line in raw.splitlines() if line]
            count = sensor_child['frames']; indexes = {}
            if type(count) is not int or not 450 < count <= 5402 or len(fault_rows) != count:
                raise ValueError('actual prefix and recovered suffix receipts absent/incomplete')
            for stream,metric in (('public_sensor_stream','sensor_stream'),('derived_sensor_stream','derived_sensor_stream')):
                raw = read(stream+'/frames.jsonl', json_data=False, required=True)
                indexes[stream] = [json.loads(line) for line in raw.splitlines() if line]
                final = sensor_child['final_metrics'][metric]
                if (len(indexes[stream]) != count or final.get('frames') != count or final.get('rejected_frames') != 0
                        or final.get('index') != reference(P/stream/'frames.jsonl')):
                    raise ValueError('original/derived source index or final count differs')
            if any(m['sensor_fault'].get('frames') != count for m in
                    (sensor_child['final_metrics'],worker['rgbd_final_metrics'])):
                raise ValueError('fault receipt count differs from actual final metrics')
            last_stamp = last_sim = None; changed_prefix = 0
            for i,row in enumerate(fault_rows):
                active = i < 450; metadata = []
                for stream,rows in indexes.items():
                    entry = rows[i]; packet = entry['packet']
                    expected_path = P/stream/('frame_%06d'%i)/'sensor.json'
                    if (type(entry.get('frame_index')) is not int or entry['frame_index'] != i
                            or entry.get('cycle') != 0 or entry.get('rejection') is not None
                            or packet.get('path') != str(expected_path)):
                        raise ValueError('source index frame/path/rejection differs at frame %d'%i)
                    meta = json.loads(checked_path(packet).read_bytes()); metadata.append(meta)
                    if entry.get('simulation_time_sec') != meta.get('simulation_time_sec'):
                        raise ValueError('index simulation time differs at frame %d'%i)
                original,derived = metadata
                same_meta = lambda m:{k:v for k,v in m.items() if k != 'arrays_sha256'}
                if (same_meta(original) != same_meta(derived) or original.get('run_id') != worker.get('run_id')
                        or row.get('run_id') != original['run_id'] or row.get('sequence') != original.get('sequence')
                        or row.get('source_stamp_ns') != original.get('stamp_ns')
                        or row.get('simulation_time_sec') != original.get('simulation_time_sec')
                        or not positive_int(row.get('source_stamp_ns'))
                        or (last_stamp is not None and (row['source_stamp_ns'] <= last_stamp or row['simulation_time_sec'] <= last_sim))
                        or type(row.get('frame_index')) is not int or row['frame_index'] != i
                        or type(row.get('active_until_frame')) is not int or row['active_until_frame'] != 450
                        or row.get('stress_active') is not active or row.get('seed') != fault_config['seed']
                        or any(row.get(k) != fault_config[k] for k in ('dropout_block_size_px','dropout_hold_frames'))
                        or row.get('calibration_claimed') is not False or row.get('object_truth_used') is not False):
                    raise ValueError('fault source identity/time/schedule differs at frame %d'%i)
                for key in ('original_depth_sha256','derived_depth_sha256'):
                    value = row.get(key)
                    if not isinstance(value,str) or len(value)!=64 or any(c not in '0123456789abcdef' for c in value):
                        raise ValueError('invalid depth digest at frame %d'%i)
                pixel_keys = ('original_valid_pixels','derived_valid_pixels','changed_pixels','injected_dropout_pixels')
                if (any(type(row.get(k)) is not int or row[k] < 0 for k in pixel_keys)
                        or row['changed_pixels'] != row['injected_dropout_pixels']
                        or row['derived_valid_pixels']+row['injected_dropout_pixels'] != row['original_valid_pixels']):
                    raise ValueError('dropout-only pixel accounting differs at frame %d'%i)
                if active:
                    if (row.get('random_stream') != 'SeedSequence([seed, physical_capture_frame_index])'
                            or row.get('dropout_random_stream') != 'SeedSequence([seed, 0xD0, physical_capture_frame_index // hold])'):
                        raise ValueError('active seeded schedule differs at frame %d'%i)
                    changed_prefix += int(row['changed_pixels'] > 0)
                elif (row['original_depth_sha256'] != row['derived_depth_sha256'] or row['changed_pixels'] != 0
                        or row.get('random_stream') != 'not sampled outside declared capture-frame window'
                        or row.get('dropout_random_stream') != 'inactive after declared capture-frame window'):
                    raise ValueError('recovered suffix is not unchanged original depth at frame %d'%i)
                last_stamp,last_sim = row['source_stamp_ns'],row['simulation_time_sec']
            if not changed_prefix: raise ValueError('initial stress was not actually exercised')
            fault_report.update(receipt_count=count,active_frames=450,inactive_frames=count-450,
                changed_prefix_frames=changed_prefix,boundary_receipts=fault_rows[449:451],
                source_metadata_preserved=True,inactive_receipts_equal_original_depth=True,
                pixel_arrays_recomputed_in_review=False)
        except (OSError,KeyError,TypeError,ValueError,AttributeError) as exc:
            receipt_errors.append(type(exc).__name__+': '+str(exc))
        fault_report.update(configuration_errors=fault_errors,receipt_errors=receipt_errors)
        result['transient_depth_capture_window'] = fault_report
        check('actual_transient_depth_receipts', not receipt_errors,
            'transient depth actual receipts incomplete: '+'; '.join(receipt_errors))
        arm_errors=[];arm_reports=[];suppressed_steps=set()
        try:
            arm_plan_ref=reference(C/'arm_write_barrier_plan_r1206/criteria.json')
            arm_checks_ref=reference(C/'arm_write_barrier_checks_r1207c/results.json')
            arm_native_ref=reference(C/'arm_write_barrier_fixture_r1208/results.json')
            arm_checks=json.loads(checked_path(arm_checks_ref).read_bytes())
            arm_retained_ref=reference(C/'arm_write_barrier_checks_r1207/results.json')
            arm_retained=json.loads(checked_path(arm_retained_ref).read_bytes())
            arm_native=json.loads(checked_path(arm_native_ref).read_bytes())
            arm_launch=json.loads((C/'gpu_render_task_r1251/criteria.json').read_bytes())
            arm_source_ref=reference(C/'source_manifest_r1207c.json')
            if (arm_checks.get('all_passed') is not True or arm_checks.get('source_manifest')!=arm_source_ref
                    or arm_checks.get('retained_results')!=arm_retained_ref
                    or arm_retained.get('all_passed') is not True or arm_retained.get('plan')!=arm_plan_ref
                    or arm_checks.get('runtime_unchanged') is not True or arm_checks.get('total_cases')!=305
                    or arm_launch.get('arm_write_barrier_candidate') is not True
                    or arm_launch.get('arm_write_barrier_plan')!=arm_plan_ref
                    or arm_launch.get('arm_write_barrier_checks')!=arm_checks_ref
                    or arm_launch.get('arm_write_barrier_native_fixture')!=arm_native_ref
                    or arm_launch.get('source_manifest')!=manifest
                    or arm_launch.get('retained_arm_source_manifest')!=arm_source_ref
                    or arm_launch.get('retained_arm_summary_rewritten') is not False
                    or arm_native.get('kind')!='constructed_native_arm_handoff_fixture_summary'
                    or arm_native.get('source_manifest')!=arm_source_ref or arm_native.get('checks')!=arm_checks_ref
                    or arm_native.get('original_checks')!=reference(C/'arm_write_barrier_checks_r1207/results.json')
                    or any(arm_native.get(k) is not True for k in ('all_passed','baseline_rejection_reproduced',
                        'candidate_original_native_armed','committed_callback_drain_passed','next_goal_different_baseline_passed'))
                    or arm_native.get('physical_steps')!=0 or arm_native.get('historical_raw_arm_replay') is not False
                    or arm_native.get('full_task_success') is not False or not arm_native.get('cases')):
                raise ValueError('ARM candidate plan/checks/constructed-native fixture binding differs')
            for case in arm_native['cases']:checked_path(case['result'])
            arm_config=read('production_graph/arm_write_barrier_candidate/configuration.json',required=True)
            arm_status=read('production_graph/virtual_execution/results.json',required=True)['status']
            arm_source=W/'src/alicia_flexible_grasp_supervisor/src/alicia_flexible_grasp/robot/physical_reference_client.py'
            arm_source_text=arm_source.read_text()
            arm_class=next(n for n in ast.parse(arm_source_text).body
                if isinstance(n,ast.ClassDef) and n.name=='PhysicalReferenceLease')
            arm_method=next(n for n in arm_class.body if isinstance(n,ast.FunctionDef) and n.name=='arm')
            arm_callable=''.join(inspect.getblock(arm_source_text.splitlines(True)[arm_method.lineno-1:]))
            arm_frozen=json.loads(MANIFEST.read_bytes())['canonical_source_sha256']
            if (any(cfg.get('arm_write_barrier_candidate') is not True for cfg in
                    (actual_config,graph_config,execution_config,arm_status))
                    or arm_config.get('enabled') is not True
                    or arm_config.get('policy')!='isolated_arm_same_word_commit_barrier_v1'
                    or arm_config.get('source')!=reference(W/'simulation_validation/arm_write_barrier_candidate.py')
                    or arm_config.get('original_arm_source')!=reference(W/'src/alicia_flexible_grasp_supervisor/src/alicia_flexible_grasp/robot/physical_reference_client.py')
                    or arm_config.get('original_arm_callable_sha256')!=hashlib.sha256(arm_callable.encode()).hexdigest()
                    or any(arm_frozen.get(arm_config[k]['path'])!=arm_config[k]['sha256']
                        for k in ('source','original_arm_source'))
                    or any(arm_config.get(k) is not False for k in ('production_source_modified','production_class_modified','original_arm_callable_modified'))
                    or arm_config.get('drain_budget_ns')!=100000000):
                raise ValueError('ARM lifecycle source/runtime activation differs')
            files=sorted((G/'arm_write_barrier_candidate').glob('[0-9]*.json'))
            if len(files)<2:raise ValueError('main and descent ARM lifecycle records required')
            accepted_by_hash={r['envelope_sha256']:r for r in accepted}
            bound_actions=[]
            for path in files:
                item=json.loads(path.read_bytes())
                if (item.get('policy')!=arm_config['policy'] or item.get('passed') is not True
                        or item.get('lifecycle_cleared') is not True
                        or any(item.get(k) is not False for k in ('source_timestamps_changed','action_bytes_changed','native_arm_predicates_changed','original_arm_retried','hardware_connected'))
                        or item.get('drain_budget_ns')!=100000000
                        or item['drain_deadline_ns']!=min(item['entered_ns']+100000000,item['deadline_ns'])
                        or item['deadline_ns']>item['fixed_start_ns']
                        or not item['entered_ns']<=item['drained_source_ns']<item['drain_deadline_ns']
                        or not item['drained_source_ns']<=item['exit_source_ns']<item['deadline_ns']):
                    raise ValueError('ARM lifecycle failed, changed source, or exceeded its fixed bounds')
                for name in ('action_goal.bin','template.bin','wire_plan.bin','physical_plan.bin'):
                    if checked_path(item[name])!=path.with_name(path.stem+'_'+name):
                        raise ValueError('ARM original input bytes escape this invocation')
                action=accepted_by_hash.get(item['action_goal.bin']['sha256'])
                if action is None or action['start_ns']!=item['fixed_start_ns']:
                    raise ValueError('retained original ARM envelope was not actually accepted')
                bound_actions.append(action['goal_id'])
                for entry in item['suppressed']:
                    step=entry['next_real_step']
                    if (not positive_int(step) or step>steps or step in suppressed_steps
                            or not item['entered_ns']<=entry['source_ns']<=item['exit_source_ns']
                            or entry['retained_write_stamp_ns']!=item['retained_write_stamp_ns']):
                        raise ValueError('ARM suppressed commit identity differs')
                    suppressed_steps.add(step)
                arm_reports.append(dict(record=reference(path),goal_id=action['goal_id'],suppressed=len(item['suppressed'])))
            if (len(bound_actions)!=len(set(bound_actions))
                    or set(bound_actions)!={r['goal_id'] for r in accepted[3:]}
                    or arm_status.get('arm_optional_commits_suppressed')!=len(suppressed_steps)):
                raise ValueError('ARM lifecycle/action or suppressed count is incomplete')
            found=set();previous_ctrl=None
            with (P/'round_00/trajectory.jsonl').open() as trace:
                for line in trace:
                    sample=json.loads(line);step=sample['real_mj_step_calls'];measurement=sample['measurement']
                    if step in suppressed_steps:
                        if previous_ctrl is None or measurement['ctrl']!=previous_ctrl or any(measurement['commanded_velocity_rad_s']):
                            raise ValueError('actual owner changed control during suppressed same-word commit')
                        found.add(step)
                    previous_ctrl=measurement['ctrl']
            if found!=suppressed_steps:raise ValueError('suppressed commits lack actual owner steps')
        except (OSError,KeyError,TypeError,ValueError,AttributeError) as exc:
            arm_errors.append(type(exc).__name__+': '+str(exc))
        result['arm_write_barrier']=dict(reports=arm_reports,errors=arm_errors,
            suppressed_commits=len(suppressed_steps),source_predicates_unchanged=True,
            actual_same_control_owner_steps_verified=not arm_errors,real_time_acceptance=False,
            retained_native_summary_regenerated=False,retained_source_manifest=reference(C/'source_manifest_r1207c.json'))
        check('actual_arm_lifecycle_handoff',not arm_errors,'ARM lifecycle evidence incomplete: '+'; '.join(arm_errors))

        quiesce_errors=[];quiesce_reports=[];drain_count=0;decoder_sources={}
        try:
            prefix='production_graph/quiesce_idle_drain_candidate/'
            directory=G/'quiesce_idle_drain_candidate'
            cfg=read(prefix+'configuration.json',required=True)
            policy='isolated_quiesce_terminal_idle_drain_v1'
            plan_ref=reference(C/'quiesce_idle_drain_plan_r1218/criteria.json')
            guard_ref=reference(C/'quiesce_idle_drain_plan_r1218/terminal_word_guard/criteria.json')
            checks_ref=reference(C/'quiesce_idle_drain_checks_r1219b/results.json')
            checks=json.loads(checked_path(checks_ref).read_bytes())
            criteria=json.loads((C/'quiesce_idle_drain_checks_r1219b/criteria.json').read_bytes())
            launch=json.loads((C/'gpu_render_task_r1251/criteria.json').read_bytes())
            runtime_plan=json.loads((C/'runtime_plan_r1250/criteria.json').read_bytes())
            plan=json.loads(checked_path(plan_ref).read_bytes())
            adapter=reference(W/'simulation_validation/quiesce_idle_drain_candidate.py')
            source=reference(W/'src/alicia_flexible_grasp_supervisor/src/alicia_flexible_grasp/robot/physical_reference_client.py')
            frozen=json.loads(MANIFEST.read_bytes())['canonical_source_sha256']
            quiesce_source_ref=reference(C/'source_manifest_r1219.json')
            render_plan_ref=reference(C/'render_functional_policy_r1230/criteria.json')
            render_checks_ref=reference(C/'render_functional_checks_r1231/results.json')
            render_checks=json.loads(checked_path(render_checks_ref).read_bytes())
            render_source_ref=reference(C/'source_manifest_r1231.json')
            gripper_plan_ref=reference(C/'gripper_clock_plan_r1247/criteria.json')
            axis_plan_ref=reference(C/'gripper_clock_plan_r1247/axis_handoff/criteria.json')
            gripper_checks_ref=reference(C/'gripper_clock_checks_r1248/results.json')
            gripper_checks=json.loads(checked_path(gripper_checks_ref).read_bytes())
            if (checks.get('all_passed') is not True or checks.get('source_manifest')!=quiesce_source_ref
                    or checks.get('plan')!=plan_ref or checks.get('exact_collected_test_coverage') is not True
                    or checks.get('expected_total_cases')!=checks.get('total_cases')
                    or not positive_int(checks.get('total_cases')) or checks.get('physical_task_entries')!=0
                    or checks.get('simulation_phase_success') is not False
                    or criteria.get('terminal_word_guard')!=guard_ref
                    or criteria.get('previous_manifest')!=reference(C/'source_manifest_r1207c.json')
                    or runtime_plan.get('candidate_plan')!=gripper_plan_ref or runtime_plan.get('candidate_checks')!=gripper_checks_ref
                    or gripper_checks.get('all_passed') is not True or gripper_checks.get('source_manifest')!=manifest
                    or gripper_checks.get('plan')!=gripper_plan_ref or gripper_checks.get('exact_collected_test_coverage') is not True
                    or launch.get('gripper_clock_plan')!=gripper_plan_ref or launch.get('gripper_clock_checks')!=gripper_checks_ref
                    or launch.get('gripper_axis_handoff_plan')!=axis_plan_ref
                    or launch.get('retained_render_source_manifest')!=render_source_ref
                    or launch.get('render_252_case_suite_reexecuted') is not False
                    or render_checks.get('all_passed') is not True or render_checks.get('source_manifest')!=render_source_ref
                    or render_checks.get('plan')!=render_plan_ref or render_checks.get('total_cases')!=252
                    or render_checks.get('exact_collected_test_coverage') is not True
                    or launch.get('retained_quiesce_source_manifest')!=quiesce_source_ref
                    or launch.get('retained_quiesce_result_rewritten') is not False
                    or launch.get('render_functional_plan')!=render_plan_ref
                    or launch.get('render_functional_checks')!=render_checks_ref
                    or runtime_plan.get('source_manifest')!=manifest
                    or launch.get('runtime_plan')!=reference(C/'runtime_plan_r1250/criteria.json')
                    or launch.get('quiesce_idle_drain_plan')!=plan_ref
                    or launch.get('quiesce_idle_drain_terminal_word_guard')!=guard_ref
                    or launch.get('quiesce_idle_drain_checks')!=checks_ref
                    or launch.get('quiesce_idle_drain_candidate') is not True
                    or '--quiesce-idle-drain-candidate' not in launch.get('argv',[])
                    or any(item.get('quiesce_idle_drain_candidate') is not True for item in (actual_config,graph_config))
                    or cfg.get('policy')!=policy or cfg.get('enabled') is not True or cfg.get('default')!='off'
                    or cfg.get('scope')!=dict(qualified_phase=True,virtual_execution=True,task_clock='physics')
                    or cfg.get('source')!=adapter or cfg.get('drain_budget_ns')!=100000000
                    or plan.get('original_source')!=source or plan.get('source_manifest')!=reference(C/'source_manifest_r1207c.json')
                    or any(frozen.get(ref['path'])!=ref['sha256'] for ref in (source,adapter))):
                raise ValueError('QUIESCE frozen plan/checks/source/runtime activation differs')
            source_text=checked_path(source).read_text()
            lease_class=next(n for n in ast.parse(source_text).body
                if isinstance(n,ast.ClassDef) and n.name=='PhysicalReferenceLease')
            method=next(n for n in lease_class.body if isinstance(n,ast.FunctionDef) and n.name=='quiesce')
            original=''.join(inspect.getblock(source_text.splitlines(True)[method.lineno-1:]))
            original_sha=hashlib.sha256(original.encode()).hexdigest()
            if original_sha!=plan.get('original_quiesce_callable_sha256') or original_sha!=cfg.get('original_quiesce_callable_sha256'):
                raise ValueError('original QUIESCE callable changed')
            query='    states = self.query(phases=(self.ACTIVE_IDLE, self.EXECUTING), armed=True)\n'
            reject='    if any(s.phase != self.EXECUTING or not s.goal_terminal for s in states):\n'
            dedented=textwrap.dedent(original)
            if dedented.count(query)!=1 or dedented.count(reject)!=1:
                raise ValueError('original QUIESCE derivation anchors differ')
            derived=dedented.replace(query,query+'    _candidate_observe(self, states)\n').replace(reject,
                '    if all(s.phase == self.ACTIVE_IDLE and s.goal_terminal for s in states):\n'
                '        return _candidate_drain(self, states)\n'+reject)
            patch=''.join(difflib.unified_diff(dedented.splitlines(True),derived.splitlines(True),
                fromfile='original_quiesce',tofile='isolated_quiesce'))
            decoders,decoder_sources=original_message_decoders()
            leases=sorted(directory.glob('lease_[0-9]*'))
            if not leases or [p.name for p in leases]!=['lease_%06d'%i for i in range(1,len(leases)+1)]:
                raise ValueError('QUIESCE lease installation sequence missing/incomplete')
            accepted_by_hash={row['envelope_sha256']:row for row in accepted}

            def terminal_reference(state):
                return [list(state.sdk_counts),list(state.physical_reference_rad),list(state.wire_positions_rad),
                    state.action_goal_id,state.action_goal_stamp_ns,state.goal_token,state.goal_status,state.goal_error_code]

            def ready(states):
                return all(s.phase==2 and s.goal_terminal and s.pending_complete and s.stationary for s in states)

            for lease_directory in leases:
                relative=str(lease_directory.relative_to(P))+'/'
                lease_cfg=read(relative+'configuration.json',required=True)
                if (lease_cfg.get('policy')!=policy or lease_cfg.get('original_source')!=source
                        or lease_cfg.get('drain_budget_ns')!=100000000
                        or any(lease_cfg.get(k) is not False for k in ('production_source_modified','production_class_modified','raw_query_requests_captured'))):
                    raise ValueError('QUIESCE lease derivation configuration differs')
                for key,name,expected in (('original_quiesce','original_quiesce.py',original),
                        ('derived_quiesce','derived_quiesce.py',derived),('patch','derivative.patch',patch)):
                    raw=read(relative+name,json_data=False,required=True)
                    if raw!=expected.encode() or checked_path(lease_cfg[key])!=lease_directory/name:
                        raise ValueError('QUIESCE derivation changed an unapproved original branch')
                files=sorted(lease_directory.glob('[0-9]*.json'))
                if [p.stem for p in files]!=['%06d'%i for i in range(1,len(files)+1)]:
                    raise ValueError('QUIESCE per-lease call sequence is incomplete')
                for path in files:
                    item=read(str(path.relative_to(P)),required=True)
                    if (item.get('policy')!=policy or item.get('passed') is not True
                            or item.get('lifecycle_cleared') is not True or item.get('drain_budget_ns')!=100000000
                            or type(item.get('drain_entered')) is not bool
                            or any(item.get(k) is not False for k in ('raw_query_requests_captured','historical_raw_request_replay',
                                'source_timestamps_changed','keepalives_suppressed','native_predicates_changed','arm_or_quiesce_retried'))):
                        raise ValueError('QUIESCE call failed or its scope/lifecycle differs')
                    values={}
                    for key,kind in (('action_goal.bin','action'),('template.bin','template'),
                            ('wire_plan.bin','trajectory'),('physical_plan.bin','trajectory')):
                        raw_path=checked_path(item[key])
                        if raw_path!=path.with_name(path.stem+'_'+key):
                            raise ValueError('QUIESCE raw input reference escapes its invocation')
                        values[kind if kind!='trajectory' else key]=decode_original_message(kind,raw_path.read_bytes(),decoders)
                    template=values['template'];action=values['action']
                    accepted_action=accepted_by_hash.get(item['action_goal.bin']['sha256'])
                    if (accepted_action is None or accepted_action['goal_id']!=action.goal_id.id
                            or accepted_action['start_ns']!=action.goal.trajectory.header.stamp.to_nsec()
                            or any(item.get(k)!=getattr(template,k) for k in ('binding_id','episode_id','goal_token',
                                'model_sha256','proof_sha256','wire_trajectory_sha256','physical_trajectory_sha256'))
                            or item['wire_trajectory_sha256']!=hashlib.sha256(message_bytes(values['wire_plan.bin'].joint_trajectory)).hexdigest()
                            or item['physical_trajectory_sha256']!=hashlib.sha256(message_bytes(values['physical_plan.bin'].joint_trajectory)).hexdigest()):
                        raise ValueError('QUIESCE original action/trajectory/template binding differs')
                    absolute_ns=min(template.deadline_ns,template.episode_deadline_ns)
                    if (not positive_int(item.get('call_source_ns')) or not positive_int(item.get('completed_source_ns'))
                            or not template.issued_ns<=item['call_source_ns']<=item['completed_source_ns']<absolute_ns
                            or any(type(item.get(k)) not in (int,float) or not math.isfinite(item[k]) for k in ('call_clock','completed_clock'))
                            or item['completed_clock']<item['call_clock']):
                        raise ValueError('QUIESCE original source clocks/deadlines differ')
                    queries=item.get('queries',[]);decoded=[]
                    previous_ns=item['call_source_ns'];previous_clock=item['call_clock']
                    if not queries:raise ValueError('QUIESCE lacks original returned QUERY states')
                    for query_row in queries:
                        now=query_row['observed_source_ns'];clock=query_row['observed_clock']
                        if (type(now) is not int or type(clock) not in (int,float) or not math.isfinite(clock)
                                or not previous_ns<=now<=item['completed_source_ns']
                                or not previous_clock<=clock<=item['completed_clock']
                                or len(query_row.get('states',[]))!=2):
                            raise ValueError('QUIESCE query source order or paired endpoints differ')
                        previous_ns,previous_clock=now,clock
                        states=[]
                        for row in query_row['states']:
                            raw=bytes.fromhex(row['serialized_hex'])
                            if hashlib.sha256(raw).hexdigest()!=row['sha256']:
                                raise ValueError('QUIESCE retained native state bytes changed')
                            state=decode_original_message('state',raw,decoders)
                            projection=dict(source_ns=state.header.stamp.to_nsec(),phase=int(state.phase),code=state.code,
                                binding_id=state.binding_id,goal_token=state.goal_token,action_goal_id=state.action_goal_id,
                                goal_terminal=bool(state.goal_terminal),goal_status=int(state.goal_status),
                                goal_error_code=int(state.goal_error_code),pending_complete=bool(state.pending_complete),
                                stationary=bool(state.stationary),sdk_counts=list(state.sdk_counts),sdk_stamp_ns=int(state.sdk_stamp_ns),
                                request_sequence=int(state.request_sequence),last_command_sequence=int(state.last_command_sequence))
                            if (any(row.get(k)!=value for k,value in projection.items()) or state.phase not in (2,4)
                                    or not state.evidence_valid or not 0<=now-state.header.stamp.to_nsec()<=500000000
                                    or any(getattr(state,k)!=getattr(template,k) for k in ('binding_id','previous_binding_id',
                                        'owner_token','epoch_ns','selection_generation','plan_sha256','model_sha256','deadline_ns',
                                        'episode_id','episode_deadline_ns','goal_token','proof_sha256','physical_trajectory_sha256',
                                        'wire_trajectory_sha256','stop_duration_sec'))
                                    or list(state.bias_rad)!=list(template.bias_rad)
                                    or state.action_goal_id!=action.goal_id.id or state.action_goal_stamp_ns!=action.goal_id.stamp.to_nsec()
                                    or not math.isfinite(state.monotonic_remaining_sec)
                                    or not 0.<state.monotonic_remaining_sec<=template.episode_duration_sec+1e-6
                                    or not math.isfinite(state.outer_monotonic_remaining_sec)
                                    or not 0.<state.outer_monotonic_remaining_sec<=template.maximum_duration_sec+1e-6):
                                raise ValueError('QUIESCE raw paired state projection/source/identity differs')
                            states.append(state)
                        decoded.append(states)
                    if item['drain_entered']:
                        drain_count+=1
                        if (ready(decoded[0]) or len(decoded)<2
                                or not all(s.phase==2 and s.goal_terminal for states in decoded for s in states)
                                or tuple(decoded[0][0].sdk_counts)!=tuple(decoded[0][1].sdk_counts)
                                or decoded[0][0].goal_status!=decoded[0][1].goal_status
                                or decoded[0][0].goal_error_code!=decoded[0][1].goal_error_code
                                or not ready(decoded[-1])
                                or item['drain_deadline_ns']!=min(absolute_ns,item['entered_ns']+100000000)
                                or item['drain_deadline_clock']!=min(item['local_deadline'],item['outer_deadline'],item['entered_clock']+.1)
                                or not item['call_source_ns']<=item['entered_ns']<=item['drained_ns']<item['drain_deadline_ns']
                                or not item['call_clock']<=item['entered_clock']<=item['drained_clock']<item['drain_deadline_clock']
                                or not queries[-1]['observed_source_ns']<=item['drained_ns']<=item['completed_source_ns']
                                or not queries[-1]['observed_clock']<=item['drained_clock']<=item['completed_clock']
                                or item['completed_clock']>=min(item['local_deadline'],item['outer_deadline'])
                                or any([terminal_reference(s) for s in states]!=item['retained_terminal_references'] for states in decoded)
                                or item['returned_state_sha256']!=[row['sha256'] for row in queries[-1]['states']]):
                            raise ValueError('QUIESCE drain did not preserve terminal words and bounded original ready states')
                    elif ready(decoded[0]):
                        if len(decoded)!=1 or item['returned_state_sha256']!=[row['sha256'] for row in queries[0]['states']]:
                            raise ValueError('original ready-idle return changed')
                    elif not (len(decoded)==1 and all(s.phase==4 and s.goal_terminal for s in decoded[0])):
                        raise ValueError('unmodified original executing branch entry differs')
                    quiesce_reports.append(dict(record=reference(path),goal_id=action.goal_id.id,
                        original_action=item['action_goal.bin'],drain_entered=item['drain_entered'],
                        paired_queries=len(queries),passed=True,lifecycle_cleared=True))
            if not quiesce_reports:raise ValueError('no actual QUIESCE call report')
        except (OSError,KeyError,TypeError,ValueError,AttributeError,ImportError,struct.error) as exc:
            quiesce_errors.append(type(exc).__name__+': '+str(exc))
        result['quiesce_idle_drain']=dict(reports=quiesce_reports,errors=quiesce_errors,
            all_reported_calls_passed=bool(quiesce_reports) and not quiesce_errors,
            actual_drain_calls=drain_count,drain_branch_exercised=bool(drain_count),
            original_message_decoders=decoder_sources,raw_query_requests_captured=False,
            historical_raw_request_replay=False,native_state_bytes_decoded=True if quiesce_reports else False,
            scope='actual isolated lease calls; original returned state bytes, not raw QUERY request replay',
            real_time_acceptance=False,retained_fixture_source_manifest=reference(C/'source_manifest_r1219.json'),
            retained_279_case_suite_reexecuted=False)
        check('actual_quiesce_idle_drain_handoff',not quiesce_errors,
            'QUIESCE activation/derivation/original-state lifecycle incomplete: '+'; '.join(quiesce_errors))
        required_missing = any(x['required'] for x in result['missing']) or any(x['required'] for x in result['parse_errors'])
        check('required_evidence_complete', not required_missing, 'one or more required original records are missing/incomplete')
        passed = bool(result['checks']) and all(result['checks'].values())
        result.update(simulation_phase_success=passed, full_task_passed=passed,
            classification='complete_supplemental_to_loaded_closure_phase_passed' if passed else
                'independent_phase_not_passed_or_incomplete',
            supplemental_motion_started=bool(accepted and arrivals))
    except Exception as exc:
        result['review_error'] = dict(type=type(exc).__name__, message=str(exc))
        result['classification'] = 'independent_phase_review_incomplete'
        result['simulation_phase_success'] = result['full_task_passed'] = False
    finally:
        task_at_cleanup = unit_info(TASK); result['task_at_cleanup'] = task_at_cleanup
        owned = [('simulation-render-data-r1253.service', 'simulation_validation.render_broker',
                  C/'render_task_r1253/session.json'),
                 (DISPATCH, 'simulation_validation.gpu_registration_dispatch', C/'link_r1252/session.json'),
                 (BROKER, 'simulation_validation.gpu_broker', C/'link_r1252/session.json')]
        cleanup = ([close_render_reviewed()]+[close_exact(unit, module, session) for unit, module, session in owned[1:]]
            if inactive(task_at_cleanup) else [dict(unit=unit, attempted=False,
                error='task is no longer inactive; owned data service left untouched', after=unit_info(unit))
                for unit, _, _ in owned])
        result['cleanup'] = cleanup
        result['cleanup_complete'] = all(not row.get('error') and inactive(row['after']) for row in cleanup)
        result.update(display_before=display_before, display_after=unit_info(DISPLAY),
            resident_display_untouched=True, load_unit_observation_only=unit_info('simulation-load-r1118.service'),
            missing_original_results_fabricated=False)
        write_new(out/'results.json', result)
        (out/'reviewer.py').write_bytes(Path(__file__).read_bytes())
        storage.validate(out, expected=binding)
    print(json.dumps(dict(output=str(out), classification=result['classification'],
        simulation_phase_success=result['simulation_phase_success'], physical_steps=result.get('physical_steps'),
        reasons=result['reasons'], cleanup_complete=result['cleanup_complete']), ensure_ascii=False))
    return 0 if result['cleanup_complete'] and not result.get('review_error') else 2


if __name__ == '__main__':
    raise SystemExit(main())
