"""One current-runtime observation using unchanged original predicates; no motion."""
from pathlib import Path
from dataclasses import asdict
import hashlib
import importlib.util
import json
import os
import sys
import time

W = Path(__file__).resolve().parents[2]
B = Path('/home/zhuyupei/ssd_data/实验记录/Robot-Controller')
M = B/'maintenance/r27_observation_planning_20261102'
P = M/'planar_target_attempt_20261104_r2'
S = B/'ros_log/full_latest_r27_timing_manual_20261103_r1'
O = M/'timing_fix_manual_restart_20261103_r1'
sys.path.insert(0, str(W/'tools'))
from experiment_storage import select

def ref(path):
    return dict(path=str(path.resolve()), sha256=hashlib.sha256(path.read_bytes()).hexdigest())

def pinned(reference):
    raw = Path(reference['path']).read_bytes()
    assert hashlib.sha256(raw).hexdigest() == reference['sha256'], reference['path']
    return json.loads(raw)

def load(relative, release):
    path = W/relative
    assert ref(path)['sha256'] == release['source_sha256'][relative]
    spec = importlib.util.spec_from_file_location('_planar_'+path.stem, path)
    module = importlib.util.module_from_spec(spec)
    sys.modules[spec.name] = module
    exec(compile(path.read_bytes(), str(path), 'exec'), module.__dict__)
    return module

def main():
    assert __debug__ and sys.flags.no_user_site
    accepted_ref = dict(path=str(S/'planar_target_retry_acceptance_20261104_r2/result.json'),
        sha256='caa5c3e8dd2f35211eb51bdba302625bf1e292d25a59a8a263873ac71300e2cf')
    accepted = pinned(accepted_ref)
    assert all(accepted.get(k) is True for k in ('passed', 'manual_only', 'all_configured_nodes_started', 'source_cache_process_binding'))
    assert accepted.get('automatic_grasp_started') is False
    contract = pinned(accepted['contract']); release = pinned(contract['release'])
    storage = select('ssd'); binding = storage.validate(P, expected=contract['storage'])
    os.environ.update(storage.environment(P/'typed_observer_ros', session=S))
    typed = load('tools/diagnostics/verify_physical_reference_startup.py', release)
    readiness = load('.runtime/r27_observation_planning_20261102/post_trajectory_acceptance/typed_readiness.py', release)
    assets_ref = ref(O/'startup_artifacts.json'); assets = pinned(assets_ref)
    typed.verify_assets(assets); native = typed.native_module(assets)
    session, config, current_release = native.validate_contract(contract)
    assert session == S and current_release == release
    typed.verify_accepted_release_binding(assets, contract, release)
    assert release['driver_build'] == assets['formal_build']
    assert all(release['source_sha256'].get(k) == v for k, v in assets['source_sha256'].items())
    history_validation_ref = dict(path=str(M/'planar_target_attempt_20261104_r1/history/history_validation.json'),
        sha256='beb318ae59bcac6a63a1bbf2aad2ddb727b7fb82bb0aed90d8115becee78758b')
    history_validation = pinned(history_validation_ref)
    assert history_validation['passed'] is True and history_validation['source_record_unchanged'] is True
    assert history_validation['current_release'] == contract['release']
    pinned(history_validation['source_manifest'])
    source_bag = history_validation['source_bag']
    assert ref(Path(source_bag['path'])) == source_bag
    history_ref = history_validation['history']; actions_ref = history_validation['actions']
    history = readiness.validate_transport_history(pinned(history_ref), pinned(actions_ref))
    previous = pinned(dict(path=str(S/'typed_acceptance_after_alignment_r1/result.json'),
        sha256='aa375b311d9c04013e07f97ef4ed085e3c2ec93756ead4be6c7de2fe189d9a2d'))
    assert accepted['nodes'] == previous['nodes'] and accepted['core_service'] == previous['core_service']
    assert history.record_epoch_ns == previous['state']['epoch_ns']
    failed_boundary_ref = dict(path=str(M/'planar_target_attempt_20261104_r1/history/recorded_failed_task_boundary.json'),
        sha256='ad55dc39c45b9ee2d736dd421ac56ad0afccd560daa4df66c642346162b5be33')
    failed_boundary = pinned(failed_boundary_ref)
    assert failed_boundary['passed'] is True and failed_boundary['source_record_unchanged'] is True
    assert failed_boundary['source_bag'] == source_bag
    assert failed_boundary['source_manifest'] == history_validation['source_manifest']
    assert failed_boundary['hand_goal_count'] == failed_boundary['hand_result_count'] == 0
    expected_task = failed_boundary['last_task']
    assert expected_task['state'] == 'FAILED' and expected_task['active'] is False and expected_task['success'] is False
    def known_failed_task(message):
        # This invocation binds the exact closed pre-close failure. The original
        # current Session/start_cb accepts an inactive prior FAILED task and owns
        # the new selection/plan. Old H4's IDLE-only precondition is not used.
        assert message._connection_header.get('callerid') == '/grasp_task_node'
        assert message._connection_header.get('latching') == '1'
        actual = {k: getattr(message, k) for k in ('state', 'stage', 'active', 'success', 'message')}
        actual['stamp_ns'] = message.header.stamp.to_nsec()
        assert actual == expected_task
        assert 'HOLDING' not in message.message and 'GRASP_HOLD_UNVERIFIED' not in message.message
        return actual
    record = dict(schema=1, passed=False, started_ns=time.time_ns(), operator=ref(Path(__file__)),
        native_acceptance=accepted_ref, assets=assets_ref, transport_history=asdict(history),
        recorded_history=history_ref, recorded_actions=actions_ref, history_validation=history_validation_ref,
        closed_failed_task_boundary=failed_boundary_ref, task_state_reset=False,
        initial_startup_claimed=False, primary_instances_unchanged=True,
        motion_commands_sent=False, mode_commands_sent=False, temperature_queried=False,
        torque_disable_commands_sent=False, typed_mutation_requests_sent=False,
        physical_grasp_verified=False, cold_check_executed=False, services_restarted=False)
    observer = monitor = None
    import rospy
    import rosgraph
    from alicia_d_driver.msg import PhysicalReferenceState, PhysicalReferenceCommand
    from alicia_d_driver.srv import SetPhysicalReference, SetPhysicalReferenceRequest
    from alicia_flexible_grasp_supervisor.msg import GraspState
    try:
        rospy.init_node('planar_original_typed_continuation', anonymous=True, disable_rosout=True)
        master = rosgraph.Master(rospy.get_name())
        record['initial_task'] = known_failed_task(rospy.wait_for_message('/grasp/state', GraspState, timeout=3.))
        for kind in (PhysicalReferenceState, PhysicalReferenceCommand, SetPhysicalReference):
            assert kind._md5sum == assets['type_md5'][kind._type]
            module_path = Path(sys.modules[kind.__module__].__file__).resolve()
            assert ref(module_path)['sha256'] == assets['current_sha256'][str(module_path)]
        before = typed.runtime_binaries(accepted, assets)
        graph = typed.graph_bindings(master, assets, probe=True)
        for key, value in assets['required_parameters'].items():
            assert rospy.get_param(key) is value and config['parameters'].get(key) is value
        monitor = native.Monitor(config); observer = typed.Observer(rospy)
        startup = pinned(ref(S/'startup.json'))
        deadline = time.monotonic()+12.; last = None
        while time.monotonic() < deadline:
            try:
                manual = monitor.sample(startup['started_ns'])
                assert manual['epoch_ns'] == accepted['state']['epoch_ns']
                ready = readiness.observed_ready(observer, manual['epoch_ns'], rospy, assets, history, startup=typed)
                break
            except RuntimeError as exc:
                last = str(exc); time.sleep(.02)
        else:
            raise RuntimeError('original continuation not ready: '+str(last))
        record['observed_contract'] = ready
        query_states = {}
        for (name, _owner), key in zip(typed.SERVICES.items(), ('driver', 'hardware')):
            request = SetPhysicalReferenceRequest(); request.operation = request.QUERY
            response = typed.bounded_query(rospy.ServiceProxy(name, SetPhysicalReference), request)
            assert response.success is True and response.code == 'LEGACY'
            query_states[key] = response.state
        record['fixed_query_source_wait'] = {}
        record['post_query_contract'] = readiness.wait_for_fixed_query_sources(
            observer, manual['epoch_ns'], rospy, assets, history, query_states,
            record['fixed_query_source_wait'], startup=typed)
        health = native.load(native.REMOTE)
        remote_binding = health.load_binding(Path(accepted['remote_startup_binding']['path']), accepted['remote_startup_binding']['sha256'])
        remote_output = P/'typed_remote_readiness'
        storage.validate(remote_output, expected=binding); remote_output.mkdir(exist_ok=False)
        remote = health.evaluate(remote_binding, remote_output)
        record['remote_readiness'] = remote
        assert remote['passed'] is True and remote['dependency_ready'] is True
        typed.verify_assets(assets); native.validate_contract(contract)
        assert native.node_snapshot(master, accepted['core_service'], config, rospy.get_name()) == (accepted['nodes'], accepted['auxiliary_nodes'])
        assert native.properties(accepted['core_unit']) == accepted['core_service']
        assert native.process(master.getPid()) == accepted['master_identity']
        simulation = native.properties(startup['components']['simulation']['unit'])
        assert simulation['MainPID'] == str(accepted['simulation']['pid'])
        assert simulation['InvocationID'] == accepted['simulation']['invocation_id']
        assert simulation['ControlGroup'] == accepted['simulation']['control_group']
        assert typed.runtime_binaries(accepted, assets) == before
        after_graph = typed.graph_bindings(master, assets)
        assert after_graph['topics'] == graph['topics']
        assert all(after_graph['services'][n]['uri'] == v['uri'] for n, v in graph['services'].items())
        for key, value in assets['required_parameters'].items():
            assert rospy.get_param(key) is value
        final = monitor.sample(startup['started_ns']); assert final['epoch_ns'] == manual['epoch_ns']
        record['final_task'] = known_failed_task(rospy.wait_for_message('/grasp/state', GraspState, timeout=3.))
        record['final_contract'] = readiness.observed_ready(observer, final['epoch_ns'], rospy, assets, history, startup=typed)
        assert 0 <= time.time_ns()-remote['finished_ns'] < 30_000_000_000
        record.update(passed=True, binaries=before, graph_before=graph, graph_after=after_graph,
            final_manual_window=final, typed_post_trajectory_contract_ready=True)
    except BaseException as exc:
        record['error'] = repr(exc)
        raise
    finally:
        if observer is not None: observer.close()
        if monitor is not None: monitor.close()
        record['finished_ns'] = time.time_ns()
        path = P/'typed_continuation_result.json'; storage.validate(path, expected=binding)
        raw = (json.dumps(record, ensure_ascii=False, indent=2, allow_nan=False)+'\n').encode()
        with path.open('xb') as stream:
            stream.write(raw); stream.flush(); os.fsync(stream.fileno())
        assert path.read_bytes() == raw
        rospy.signal_shutdown('original read-only continuation complete')
        print(json.dumps(dict(passed=record['passed'], error=record.get('error'), result=ref(path)), ensure_ascii=False))

if __name__ == '__main__':
    main()
