#!/usr/bin/python3
"""Prepared entry: stop only accepted r18 services after current evidence.

Importing this file has no ROS, device or service effects. Execution requires a
new current offline release and a fresh, instance-bound manual idle window.
"""
from pathlib import Path
import argparse
import hashlib
import json
import os
import signal
import subprocess
import sys
import time
import types
from urllib.parse import urlsplit

sys.dont_write_bytecode = True
W = Path('/home/zhuyupei/alicia_wa_full/.worktrees/protocol-v3-upgrade')
M = Path('/media/zhuyupei/SanStand')
S = M/'实验记录/Robot-Controller/ros_log/full_latest_gen41_restart_20261018T011222Z/gen58_resume_r1/observation_pose_fix/held_lattice_fix_r1/seed_wait_fix_r1/contact_feedback_fix_r1/actual_gen63_baseline_validation_20261023T041149Z/high_accuracy_grasp_r1/arrival_margin_repair_r1/integrated_failure_repair_r1/manual_full_restart_r18'
D = M/'实验记录/Robot-Controller/maintenance/planning_view_repair_20261027T071214Z/restart_r20/idle_stop_r18'
MINIMUM_FREE_BYTES = 4_831_838_208  # Existing 4.5 GiB restart admission floor.
NATIVE_SHA256 = 'c32b2bbdc36997f30ce0a8fae677f26a5bad8e23f2f1cd9fd8f64cd08e8cce86'
OLD_SHA256 = {
    'startup.json': 'cb335f3b309536685c053e13973ce55f94364cb2f5a1d6b7175a9d6fedcb0e30',
    'acceptance/result.json': '75ecdfc288c84498ebd18f41c6b1c31b473d56e4f6cfd26016b7ac7671040894',
    'contract.json': '90bc26e7295cbcac1ce325604751a20630b24ebfda5d313019d77dfba1c1bca3',
}


def require(ok, reason):
    if not ok:
        raise RuntimeError(reason)


def terminate_requested(signum, _frame):
    raise SystemExit('termination requested: signal %d' % signum)


def pinned_bytes(path, digest):
    raw = Path(path).read_bytes()
    require(hashlib.sha256(raw).hexdigest() == digest, 'source changed: ' + str(path))
    return raw


def pinned_json(reference):
    return json.loads(pinned_bytes(reference['path'], reference['sha256']))


def save(path, value):
    raw = (json.dumps(value, ensure_ascii=False, indent=2, allow_nan=False) + '\n').encode()
    with path.open('xb') as stream:
        stream.write(raw)
        stream.flush()
        os.fsync(stream.fileno())
    require(path.read_bytes() == raw, 'audit readback differs: ' + str(path))
    descriptor = os.open(str(path.parent), os.O_RDONLY | os.O_DIRECTORY)
    try:
        os.fsync(descriptor)
    finally:
        os.close(descriptor)


def native_observer():
    path = W/'tools/full_stack_start.py'
    raw = pinned_bytes(path, NATIVE_SHA256)
    module = types.ModuleType('r20_stop_native_observer')
    module.__file__ = str(path)
    exec(compile(raw, str(path), 'exec'), module.__dict__)
    return module


def checked_release(native, reference):
    release = pinned_json(reference)
    require(release.get('kind') == 'current_offline_release', 'a current offline release is required')
    require(str(release.get('generation', '')).startswith('PLANNING_VIEW_REPAIR_'), 'wrong release generation')
    require(Path(release['actual_regression']['path']).name == 'result.json', 'wrong regression evidence path')
    # The frozen verifier checks installed source hashes, every collected case
    # and phase, current discovery scope, exclusions and truthful skip status.
    evidence = native.release_evidence(release)
    run = native.read_ref(release['actual_regression'])
    require(run.get('offline_scope_complete') is True, 'current full offline scope is incomplete')
    require(run.get('passed') is True, 'current offline regression failed')
    return release, evidence


def storage_guard(native, release):
    result = native.storage(Path(release['actual_regression']['path']).parent)
    require(result['free_bytes'] >= MINIMUM_FREE_BYTES, 'restart requires at least 4.5 GiB free on SanStand')
    return result


def expected_services(startup, acceptance):
    require(startup.get('dispatched') is True and acceptance.get('passed') is True, 'old startup was not accepted')
    core = startup['components']['core']['unit']
    simulation = startup['components']['simulation']['unit']
    require(core == acceptance['core_unit'] and core != simulation, 'old service ownership differs')
    expected = {core: dict(acceptance['core_service']), simulation: dict(
        MainPID=str(acceptance['simulation']['pid']),
        InvocationID=acceptance['simulation']['invocation_id'],
        ControlGroup=acceptance['simulation']['control_group'],
        ActiveState='active', SubState='running')}
    require(all(set(row) == {'MainPID', 'InvocationID', 'ControlGroup', 'ActiveState', 'SubState'}
                for row in expected.values()), 'unexpected accepted service identity fields')
    return (core, simulation), expected


def bound_runtime(native, master, config, acceptance, order, expected, caller):
    before = {name: native.properties(name) for name in order}
    require(before == expected, 'old service instance changed')
    core = before[order[0]]
    identity = native.process(master.getPid())
    require(identity == acceptance['master_identity'], 'actual ROS master differs from old acceptance')
    require(identity['parent_pid'] == int(core['MainPID'])
            and native.in_group(identity['pid'], core['ControlGroup']), 'ROS master outside bound core')
    nodes, aliases = native.node_snapshot(master, core, config, caller)
    require(nodes == acceptance['nodes'] and aliases == acceptance['auxiliary_nodes'],
            'ROS publisher/node instances differ from old acceptance')
    require({name: native.properties(name) for name in order} == before,
            'old service changed during node identity check')
    return dict(services=before, master_identity=identity, nodes=nodes, auxiliary_nodes=aliases)


def idle_sample(observer, rospy, started_ns):
    require(not rospy.is_shutdown(), 'observer is shutting down')
    require(rospy.get_param('/gui/joint_direct_mode') is True, 'manual mode required')
    state = observer.sample(started_ns)
    require(rospy.get_param('/gui/joint_direct_mode') is True, 'manual mode changed during sample')
    require(not rospy.is_shutdown(), 'observer shut down during sample')
    return state


def wait_idle(observer, rospy, started_ns):
    deadline = time.monotonic() + 12.
    last = 'startup telemetry pending'
    while time.monotonic() < deadline:
        try:
            return idle_sample(observer, rospy, started_ns)
        except RuntimeError as exc:
            last = str(exc)
            time.sleep(min(.1, max(0., deadline - time.monotonic())))
    raise RuntimeError('fresh manual idle window unavailable: ' + last)


def unit_status(name):
    result = subprocess.run(['systemctl', '--user', 'show', name,
        '--property=MainPID,ActiveState,SubState,InvocationID,ControlGroup,LoadState'],
        capture_output=True, text=True, timeout=4.)
    return dict(returncode=result.returncode, stdout=result.stdout, stderr=result.stderr,
                properties=dict(line.split('=', 1) for line in result.stdout.splitlines() if '=' in line))


def safe_status(read_status, name):
    try:
        return read_status(name)
    except BaseException as exc:
        return dict(error=repr(exc), error_type=type(exc).__name__)


def inactive(status):
    properties = status.get('properties', {})
    return (properties.get('MainPID') == '0' and properties.get('ActiveState') == 'inactive'
            and (status.get('returncode') == 0 or properties.get('LoadState') == 'not-found'))


def stop_units(order, expected, running_status, read_status, dispatch, persist, record, before_first_stop):
    """Callbacks make sequencing testable without ROS or service operations."""
    require(len(order) == 2 and len(set(order)) == 2 and set(order) == set(expected), 'stop scope differs')
    for index, name in enumerate(order):
        require(running_status(name) == expected[name], 'service changed before stop: ' + name)
        row = dict(unit=name, attempted=False, completed=False, intent_ns=time.time_ns())
        record['stops'].append(row)
        persist('stop_%02d_intent.json' % index, dict(row))
        try:
            if index == 0:
                before_first_stop()
            # Exactly one dispatch per bound unit. Never retry, stop an alias,
            # or continue after an ambiguous/failed stop.
            row['attempted'] = True
            row['dispatch_ns'] = time.time_ns()
            result = dispatch(name)
            row.update(returncode=result.returncode, stdout=result.stdout, stderr=result.stderr)
            require(result.returncode == 0, 'stop failed: ' + name)
            row['after'] = read_status(name)
            require(inactive(row['after']), 'stopped service is not inactive: ' + name)
            row['completed'] = True
        except BaseException as exc:
            row.update(error=repr(exc), error_type=type(exc).__name__)
            raise
        finally:
            if 'after' not in row:
                row['after'] = safe_status(read_status, name)
            row['finished_ns'] = time.time_ns()
            persist('stop_%02d_result.json' % index, dict(row))


def final_outcome(record):
    rows = record['stops']
    attempted = any(row.get('attempted') for row in rows)
    final_states = record.get('after', {})
    stopped = (len(rows) == 2 and all(row.get('completed') is True for row in rows)
               and set(final_states) == set(record['stop_order'])
               and all(inactive(value) for value in final_states.values())
               and not record.get('error'))
    return dict(stopped=stopped, any_stop_attempted=attempted, partial=attempted and not stopped)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--release', type=Path, required=True)
    parser.add_argument('--release-sha256', required=True)
    args = parser.parse_args()
    require(__debug__, 'optimized Python is not supported by this prepared entry')
    require(M.is_mount() and not os.statvfs(M).f_flag & os.ST_RDONLY, 'writable SanStand required; no fallback')
    old = {name: json.loads(pinned_bytes(S/name, digest)) for name, digest in OLD_SHA256.items()}
    startup, acceptance, contract = (old[name] for name in ('startup.json', 'acceptance/result.json', 'contract.json'))
    config = pinned_json(contract['configuration'])
    binding = pinned_json(acceptance['remote_startup_binding'])
    master_uri = binding['master_uri']
    parsed = urlsplit(master_uri)
    require(parsed.scheme == 'http' and parsed.hostname and parsed.port
            and not parsed.username and not parsed.password and not parsed.query and not parsed.fragment,
            'accepted ROS master URI invalid')
    order, expected = expected_services(startup, acceptance)
    native = native_observer()
    release_ref = dict(path=str(args.release.resolve(strict=True)), sha256=args.release_sha256)
    release, release_evidence = checked_release(native, release_ref)
    initial_storage = storage_guard(native, release)
    ancestor = D
    while not ancestor.exists():
        ancestor = ancestor.parent
    require((ancestor.resolve() == M.resolve() or M.resolve() in ancestor.resolve().parents)
            and ancestor.stat().st_dev == M.stat().st_dev, 'audit parent is outside mounted SanStand')
    D.mkdir(parents=True, exist_ok=True)
    require(M.resolve() in D.resolve().parents and D.stat().st_dev == M.stat().st_dev,
            'audit directory is outside mounted SanStand')
    # Each rejected attempt keeps its own receipt, without overwriting or
    # requiring deletion of an earlier intent.
    output = D/('attempt_' + str(time.time_ns()))
    output.mkdir()
    record = dict(started_ns=time.time_ns(), new_release=release_ref, release_evidence=release_evidence,
        old_references={name: dict(path=str(S/name), sha256=digest) for name, digest in OLD_SHA256.items()},
        native_sha256=NATIVE_SHA256, master_uri=master_uri, stop_order=list(order), expected_services=expected,
        initial_storage=initial_storage, stops=[], motion_commands_sent=False,
        temperature_queried=False, torque_disable_commands_sent=False, automatic_retry=False)
    observer = None
    rospy = None
    previous_handlers = {}
    try:
        previous_handlers[signal.SIGTERM] = signal.signal(signal.SIGTERM, terminate_requested)
        previous_handlers[signal.SIGINT] = signal.signal(signal.SIGINT, signal.default_int_handler)
        os.environ['ROS_MASTER_URI'] = master_uri
        os.environ['ROS_LOG_DIR'] = str(output/'observer_ros')
        import rosgraph
        import rospy as ros_api
        rospy = ros_api
        rospy.init_node('r20_user_restart_idle_check', anonymous=True, disable_rosout=True, disable_signals=True)
        master = rosgraph.Master(rospy.get_name(), master_uri=master_uri)
        def snapshot():
            return bound_runtime(native, master, config, acceptance, order, expected, rospy.get_name())
        record['before_idle'] = snapshot()
        observer = native.Monitor(config)
        record['initial_idle'] = wait_idle(observer, rospy, startup['started_ns'])
        record['after_idle'] = snapshot()

        def final_gate():
            # Slow source/graph checks precede the final fresh sample. Keep the
            # observer alive until dispatch so shutdown cannot age the sample.
            current, evidence = checked_release(native, release_ref)
            require(current == release, 'release changed before stop')
            record['final_release_evidence'] = evidence
            record['before_stop'] = snapshot()
            record['final_storage'] = storage_guard(native, current)
            record['final_idle'] = idle_sample(observer, rospy, startup['started_ns'])
            record['final_gate_ns'] = time.time_ns()
            save(output/'intent.json', record)
            # The durable intent can involve disk wait. Sample again afterwards;
            # this final sample is persisted in the unconditional receipt.
            record['dispatch_before_idle'] = snapshot()
            record['dispatch_storage'] = storage_guard(native, current)
            record['dispatch_first_idle'] = idle_sample(observer, rospy, startup['started_ns'])
            record['dispatch_after_idle'] = snapshot()
            require(record['dispatch_before_idle'] == record['dispatch_after_idle'],
                    'runtime changed around final manual idle sample')
            record['dispatch_storage'] = storage_guard(native, current)
            record['dispatch_idle'] = idle_sample(observer, rospy, startup['started_ns'])
            require(record['dispatch_idle']['epoch_ns'] == record['final_idle']['epoch_ns'],
                    'control epoch changed while recording stop intent')

        def dispatch(name):
            return subprocess.run(['systemctl', '--user', 'stop', name],
                capture_output=True, text=True, timeout=25.)
        stop_units(order, expected, native.properties, unit_status, dispatch,
                   lambda name, value: save(output/name, value), record, final_gate)
    except BaseException as exc:
        record.update(error=repr(exc), error_type=type(exc).__name__)
        raise
    finally:
        record['after'] = {name: safe_status(unit_status, name) for name in order}
        record.update(final_outcome(record), finished_ns=time.time_ns())
        # Persist before observer cleanup: failed XML-RPC unregister/shutdown
        # cannot erase completed or uncertain stop outcomes.
        try:
            save(output/'receipt.json', record)
        finally:
            try:
                if observer is not None:
                    try:
                        observer.close()
                    except BaseException as exc:
                        save(output/'observer_close_error.json', dict(error=repr(exc)))
                if rospy is not None:
                    rospy.signal_shutdown('Bound restart admission/stop attempt ended')
            finally:
                for signum, handler in previous_handlers.items():
                    signal.signal(signum, handler)
    require(record['stopped'], 'bound services not both inactive at final audit; see receipt')
    print(json.dumps(dict(stopped=record['stopped'], receipt=str(output/'receipt.json')), ensure_ascii=False))


if __name__ == '__main__':
    main()

