"""Offline source-bound prefix replay; no ROS, services, device or bag access."""
import ast
import base64
from copy import deepcopy
import gzip
import hashlib
import importlib.util
import json
import math
import os
from pathlib import Path
import re
import sys
from types import SimpleNamespace as NS

import numpy as np

W = Path(__file__).resolve().parents[2]
B = Path('/home/zhuyupei/ssd_data/实验记录/Robot-Controller')
M = B / 'maintenance/r27_observation_planning_20261102'
P3 = M / 'planar_target_attempt_20261104_r3'
P4 = M / 'planar_target_attempt_20261104_r4'
OUT = P4 / 'bootstrap_prefix_cause_review_r1'
ROBOT = 'src/alicia_flexible_grasp_supervisor/src/alicia_flexible_grasp/robot/'


def ref(path):
    return dict(path=str(path), sha256=hashlib.sha256(path.read_bytes()).hexdigest())


def checked(reference):
    path = Path(reference['path'])
    assert ref(path) == reference
    return json.loads(path.read_bytes())


class Duration:
    def __init__(self, nanoseconds):
        self.nanoseconds = nanoseconds

    def to_sec(self):
        return self.nanoseconds // 1000000000 + self.nanoseconds % 1000000000 * 1e-9


def plan_from_points(names, points, time_key='time_from_start'):
    return NS(joint_trajectory=NS(joint_names=names, points=[NS(
        positions=p['positions'], velocities=p['velocities'],
        accelerations=p['accelerations'], effort=p['effort'],
        time_from_start=Duration(p[time_key])) for p in deepcopy(points)]),
        multi_dof_joint_trajectory=NS(points=[]))


def plain(value):
    if isinstance(value, np.ndarray):
        return value.tolist()
    if isinstance(value, np.generic):
        return value.item()
    return value


def main():
    assert __debug__ and sys.flags.no_user_site
    sys.path.insert(0, str(W / 'tools'))
    from experiment_storage import select
    idx4_ref = dict(path=str(P4/'closed_record_analysis_r2/selected_raw_payload_index.json'),
        sha256='bf41ca513ad8682cb4cb8b4283a8aa5565ad93dc613e8bb553c3e5f5775c5d09')
    idx4 = checked(idx4_ref)
    storage = select('ssd')
    binding = storage.validate(OUT, expected=idx4['storage_binding'])
    OUT.mkdir(exist_ok=False)

    def write(name, value):
        path = OUT / name
        storage.validate(path, expected=binding)
        raw = (json.dumps(value, ensure_ascii=False, indent=2, allow_nan=False, default=plain)+'\n').encode()
        with path.open('xb') as stream:
            stream.write(raw)
            stream.flush()
            os.fsync(stream.fileno())
        assert path.read_bytes() == raw
        return ref(path)

    sources = {}
    releases = {}
    for label, session in [('R3', 'full_latest_r28_static_contract_manual_20261104_r1'),
                           ('R4', 'full_latest_r29_contact_wire_manual_20261104_r1')]:
        contract = json.loads((B/'ros_log'/session/'contract.json').read_bytes())
        release = checked(contract['release'])
        releases[label] = contract['release']
        for relative in [ROBOT+n for n in ('actuation_bootstrap.py', 'observation_path_guard.py', 'moveit_planner.py')]:
            actual = ref(W/relative)
            assert actual['sha256'] == release['source_sha256'][relative]
            sources[relative] = actual

    # Only the original pure helper definitions are compiled. No replacement
    # arithmetic, threshold, validator, ROS import, retiming or actuation runs.
    pure = dict(np=np, math=math, deepcopy=deepcopy, SimpleNamespace=NS)
    guard_path = W/ROBOT/'observation_path_guard.py'
    names = {'ObservationPathError', '_array', 'segment_coefficients', '_polynomial', '_polynomial_bounds'}
    tree = ast.parse(guard_path.read_bytes(), filename=str(guard_path))
    chosen = [node for node in tree.body if isinstance(node, (ast.FunctionDef, ast.ClassDef)) and node.name in names]
    assert {node.name for node in chosen} == names
    exec(compile(ast.Module(body=chosen, type_ignores=[]), str(guard_path), 'exec'), pure)
    boot_path = W/ROBOT/'actuation_bootstrap.py'
    tree = ast.parse(boot_path.read_bytes(), filename=str(boot_path))
    chosen = [node for node in tree.body if isinstance(node, ast.FunctionDef)]
    exec(compile(ast.Module(body=chosen, type_ignores=[]), str(boot_path), 'exec'), pure)

    decoder_path = P4/'pure_message_decoder_r1.py'
    assert ref(decoder_path)['sha256'] == 'cbc107d898f268d08ee79029b5c0243fc8da4c2d68de98bb93fc04cef5bc57f1'
    reader = M/'timing_fix_independent_review_20261103_r1/audit_recorded_attempt_r4.py'
    assert ref(reader)['sha256'] == '8cbedf14420e9ea77b320ad7e6543054a85d5e7bf17d6680694709c4871c34a0'
    spec = importlib.util.spec_from_file_location('_recorded_pure_decoder', decoder_path)
    decoder = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(decoder)

    def payloads(index, topic, low, high):
        assert ref(Path(index['payloads']['path'])) == index['payloads']
        definitions = [row for row in index['connections'] if row['topic'] == topic]
        assert definitions and len({(row['type'], row['message_definition']) for row in definitions}) == 1
        definition = definitions[0]
        result = []
        with gzip.open(index['payloads']['path'], 'rt') as stream:
            for line in stream:
                row = json.loads(line)
                if row['topic'] != topic or not low <= row['bag_stamp_ns'] <= high:
                    continue
                raw = base64.b64decode(row['serialized_base64'], validate=True)
                assert hashlib.sha256(raw).hexdigest() == row['serialized_sha256']
                result.append(dict(bag_stamp_ns=row['bag_stamp_ns'], serialized_sha256=row['serialized_sha256'],
                    message=decoder.decode(raw, definition['message_definition'], definition['type'])))
        return result

    idx3_ref = dict(path=str(P3/'closed_record_analysis_r1/selected_raw_payload_index.json'),
        sha256='343e3ff982b63b1d2984b18c77caf0d395658860864eb92ab7a61a0639bfe4ae')
    idx3 = checked(idx3_ref)
    plan3s = payloads(idx3, '/move_group/result', 1793762887989786000, 1793762889046948000)
    assert len(plan3s) == 1 and plan3s[0]['message']['result']['error_code']['val'] == 1
    plan3_ref = write('r3_bootstrap_fresh_moveit_result.json', plan3s[0])
    plan4_ref = dict(path=str(P4/'closed_record_analysis_r2/moveit_results/1793786695289314031.json'),
        sha256='5f6d34f2f55406efffdcec602647af382acb1561a56551d4845a58432771d6ed')
    plan4 = checked(plan4_ref)
    states4 = payloads(idx4, '/alicia_controller/state', 1793786695200000000, 1793786695400000000)
    assert len(states4) == 10
    assert len({json.dumps([row['message']['desired'], row['message']['actual']['positions']]) for row in states4}) == 1
    states4_ref = write('r4_controller_states_200ms.json', states4)
    desired4 = states4[0]['message']['desired']
    measured4 = states4[0]['message']['actual']['positions']
    names4 = states4[0]['message']['joint_names']

    action3_ref = dict(path=str(P3/'closed_record_analysis_r1/closed_record_action_audit.json'),
        sha256='5a6fee575b49e8329e8f6fc0f7b791d6db1042c3ab9b5b99028a183da6dc921a')
    goal3 = checked(action3_ref)['action_goals'][0]['message']
    log3 = B/'ros_log/full_latest_r28_static_contract_manual_20261104_r1/core.log'
    audits3 = []
    for number, line in enumerate(log3.read_text().splitlines(), 1):
        if '[1793762889.176503]' in line and 'Controller reference continuous speed audit: ' in line:
            audits3.append(dict(line=number, text=line, value=json.loads(line.split('audit: ', 1)[1])))
    assert len(audits3) == 1
    desired3 = dict(positions=audits3[0]['value']['bridge_start_joint_positions_rad'], velocities=[0.]*6, accelerations=[0.]*6)
    measured3 = goal3['first_point']['positions']

    def replay(label, recorded, desired, measured):
        trajectory = recorded['message']['result']['planned_trajectory']['joint_trajectory']
        names = trajectory['joint_names']
        assert names == ['Joint%d'%i for i in range(1,7)]
        assert trajectory['points'][0]['positions'] == measured
        plan = plan_from_points(names, trajectory['points'])
        observations = []
        traces = []

        def trace(frame, event, arg):
            if frame.f_code.co_filename == str(boot_path):
                if event == 'call' and frame.f_code.co_name == '_require_response':
                    v = frame.f_locals
                    observations.append({k:np.asarray(v[k]).copy() for k in ('endpoint', 'start', 'desired')})
                if event == 'exception' and frame.f_code.co_name == 'bounded_observation_prefix':
                    v = frame.f_locals
                    traces.append(dict(line=frame.f_lineno, exception_type=arg[0].__name__, message=str(arg[1]),
                        segment_index=v.get('index'), parameter=v.get('lo'),
                        lower=plain(v.get('lower')), upper=plain(v.get('upper')),
                        coefficients=plain(v.get('coefficients'))))
            return trace

        assert sys.gettrace() is None
        sys.settrace(trace)
        result = None
        error = None
        try:
            result = pure['bounded_observation_prefix'](plan, controller_reference=NS(**desired), measured_origin=measured)
        except ValueError as exc:
            error = dict(type=type(exc).__name__, message=str(exc))
        finally:
            sys.settrace(None)
        assert len(observations) == 1
        observation = observations[0]
        endpoint = observation['endpoint']
        command = endpoint-np.asarray(desired['positions'])
        progress = endpoint-np.asarray(measured)
        response = (np.abs(command) >= .023-1e-9) & (command*progress > 0.)
        diagnostics = dict(label=label, source_point_count=len(trajectory['points']),
            source_duration_ns=trajectory['points'][-1]['time_from_start'], source_start=measured,
            controller_desired=desired, endpoint=endpoint, measured_progress=progress,
            command_delta=command, response_pass_per_joint=response,
            endpoint_max_abs_progress=float(np.max(np.abs(progress))),
            endpoint_max_abs_command=float(np.max(np.abs(command))),
            admitted=result is not None, error=error, original_function_exception_trace=traces,
            prefix_point_count=len(result.joint_trajectory.points) if result else None,
            source_unchanged=True)
        if traces:
            coefficients = np.asarray(traces[0]['coefficients'])
            stop = traces[0]['parameter']
            derivative = coefficients[:,1:]*np.arange(1,coefficients.shape[1])
            dlo,dhi = pure['_bounds'](derivative,stop)
            diagnostics['source_prefix_derivative_bounds_normalized_time'] = dict(lower=dlo,upper=dhi)
            diagnostics['same_prefix_monotone_each_joint'] = bool(np.all(np.where(progress>=0.,dlo,-dhi)>=-1e-12))
        return diagnostics

    r3 = replay('R3 successful bootstrap control', plan3s[0], desired3, measured3)
    r4 = replay('R4 failed bootstrap same original function', plan4, desired4, measured4)
    assert r3['admitted'] and not r4['admitted']
    assert goal3['point_count'] == 2
    assert np.max(np.abs(np.asarray(r3['endpoint'])-goal3['last_point']['positions'])) < 1e-12
    final3 = plan_from_points(goal3['joint_names'], [goal3['first_point'],goal3['last_point']], 'time_from_start_ns')
    pure['validate_bounded_observation_prefix'](final3,NS(**desired3),measured3)
    r3.update(actual_action_endpoint_matches_original_source_clip=True,
              final_recorded_curve_and_controller_bridge_validator_passed=True)
    receipt = dict(kind='r4_original_bootstrap_prefix_source_bound_replay', storage_binding=binding,
        script=ref(Path(__file__)), production_sources=sources, releases=releases,
        sources=dict(r3_selected_payload_index=idx3_ref,r4_selected_payload_index=idx4_ref,
            r3_fresh_moveit_result=plan3_ref,r4_fresh_moveit_result=plan4_ref,
            r3_action_audit=action3_ref,r3_bridge_audit=dict(path=str(log3),line=audits3[0]['line'],
                exact_line_sha256=hashlib.sha256(audits3[0]['text'].encode()).hexdigest()),
            r4_controller_states=states4_ref,decoder=ref(decoder_path),reader=ref(reader)),
        results=dict(R3=r3,R4=r4), limits=dict(max_joint_excursion_rad=.025,min_directional_command_rad=.023),
        limitations=['Pure original prefix algorithm only; no current ROS or MoveIt call.',
            'R4 actual/controller states identical across all 10 recorded packets in the 200 ms bracket; callback identity itself was not separately recorded.',
            'R3 measured origin is the retained original plan/action start; desired is the original controller bridge proof.',
            'R4 failed before original retiming/path/trajectory dispatch; no alternative path or action was authorized or attempted.'],
        ros_connected=False, device_accessed=False, bag_scanned=False, production_modified=False,
        action_dispatched=False, physical_grasp_verified=False)
    output = write('replay_receipt.json',receipt)
    print(json.dumps(dict(receipt=output, R3_command=r3['command_delta'], R4_command=r4['command_delta'],
        R4_endpoint=r4['endpoint'], R4_error=r4['error'], R4_trace=r4['original_function_exception_trace'],
        R4_monotone=r4.get('same_prefix_monotone_each_joint')),default=plain,ensure_ascii=False))


if __name__ == '__main__':
    main()
