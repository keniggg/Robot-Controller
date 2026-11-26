"""Recorded-input phase-one replay using unchanged production task/geometry code.

Only run via simulation_validation.isolation. This does not run the robot's
execution start service, MoveIt planning, camera acquisition or physics.
"""
import argparse
import base64
from collections import Counter
import gzip
import hashlib
import importlib.util
import io
import json
import os
from pathlib import Path
import random
import sys
import traceback

from .catalog import load_catalog, verify_record, load_geometry
from .evidence import checked_path, read_json, reference, write_new, plain, digest, canonical
from .transport import ReplayTransport, parameter_tree

WORKSPACE = Path(__file__).resolve().parents[1]
TOPICS = (
    '/perception/object', '/grasp_6d/object_geometry', '/grasp_6d/plan_enriched',
    '/grasp_6d/preview_plan_enriched', '/joint_states', '/alicia_d/accepted_joint_states',
    '/alicia_d/sdk_command', '/alicia_d/control_reference_epoch', '/gui/joint_direct_mode',
    '/alicia_d/actuation_status', '/perception/raw_object_detected',
    '/perception/unknown/detector_status', '/grasp/state', '/grasp/task_event',
    '/grasp_6d/status', '/grasp_mode/initial_preflight_attempt',
    '/grasp_mode/observe_return_measurement_ack', '/grasp_mode/observe_return_measurement_request',
    '/tf', '/tf_static', '/move_group/result', '/move_group/goal')
DELAY_TOPICS = ('/perception/object', '/grasp_6d/object_geometry',
                '/grasp_6d/plan_enriched', '/grasp_6d/preview_plan_enriched')


def original_module(name, relative_path):
    if name not in sys.modules:
        spec = importlib.util.spec_from_file_location(name, str(WORKSPACE / relative_path))
        module = importlib.util.module_from_spec(spec)
        sys.modules[name] = module
        spec.loader.exec_module(module)
    return sys.modules[name]


def first_failure(rows, case):
    # First FAILED task publication is distinct from the later inactive/slot
    # release publication. Pre-start failures have no such state: say so.
    for row in rows:
        message = row['class']().deserialize(row['bytes'])
        if (row['topic'] == '/grasp/state' and message.state == 'FAILED'
                and row['header_stamp_ns'] >= case['record_minimum_stamp_ns']):
            return dict(kind='first_recorded_task_failure', source='/grasp/state',
                source_stamp_ns=row['header_stamp_ns'], bag_receive_ns=row['bag_receive_ns'],
                stage=message.stage, state=message.state, reason=message.message,
                message_sha256=hashlib.sha256(row['bytes']).hexdigest(),
                root_cause_proven_by_state_message=False)
    return dict(kind='pre_start_runner_failure', source_ref=case['artifact_refs']['command_result'],
        source_stamp_ns=None, bag_receive_ns=None, stage='pre_start_preview_admission',
        reason=case['historical_failure_reason'],
        missing_reason='no FAILED task message; runner artifact does not retain exact ROS reception timestamp',
        root_cause_proven_by_state_message=False)


def read_events(case, output):
    import rosbag
    import roslib.message
    bag_path = checked_path(case['bag_ref'])
    if bag_path.stat().st_size != case['bag_ref']['size_bytes']:
        raise ValueError('bag size differs')
    rows, definitions = [], {}
    geometry_receipts = []
    file_path = output / 'events.jsonl.gz'
    with rosbag.Bag(str(bag_path), 'r') as bag, file_path.open('xb') as raw_stream:
        with gzip.GzipFile(filename='', mode='wb', fileobj=raw_stream, mtime=0) as stream:
            for index, (topic, raw, stamp) in enumerate(bag.read_messages(topics=TOPICS, raw=True)):
                type_name, data, md5, position, cls = raw
                native = roslib.message.get_message_class(type_name)
                if native is not None and native._md5sum == md5:
                    cls = native
                message = cls().deserialize(data)
                header = getattr(message, 'header', None)
                source_ns = header.stamp.to_nsec() if header is not None else None
                key = type_name + ':' + md5
                definitions[key] = dict(type=type_name, md5sum=md5, definition=cls._full_text)
                row = dict(index=index, topic=topic, type=type_name, md5sum=md5,
                    bag_receive_ns=stamp.to_nsec(), header_stamp_ns=source_ns,
                    payload_sha256=hashlib.sha256(data).hexdigest(), payload_base64=base64.b64encode(data).decode('ascii'))
                stream.write(canonical(row) + b'\n')
                rows.append(dict(row, **{'bytes':data, 'class':cls}))
                if topic == '/grasp_6d/object_geometry' and source_ns == case['geometry_timestamps']['source_stamp_ns']:
                    geometry_receipts.append(stamp.to_nsec())
    if not rows:
        raise ValueError('no recorded state inputs')
    definitions_ref = write_new(output / 'message_definitions.json', definitions)
    return rows, dict(events=reference(file_path), message_definitions=definitions_ref,
        original_bag=case['bag_ref'], bag_sha256_verified=True,
        events_count=len(rows), topics=dict(Counter(r['topic'] for r in rows)),
        geometry_bag_receive_ns=geometry_receipts,
        absent_topics=[topic for topic in TOPICS if not any(r['topic']==topic for r in rows)],
        headers_preserved=True, bag_receive_ns_preserved=True)


def geometry_replay(case):
    import numpy as np
    from alicia_flexible_grasp.grasp.gripper_geometry import (GripperGeometry,
        ANALYTICAL_SUPPORT_CLEARANCE_M)
    from alicia_flexible_grasp.grasp.tabletop_geometry_candidates import generate_tabletop_proposals
    module = original_module('_simulation_original_remote',
        'src/alicia_flexible_grasp_supervisor/scripts/remote_grasp6d_node.py')
    params = parameter_tree(read_json(case['params_ref'])['parameters'])
    remote = params['grasp_6d']['remote']
    g = remote['gripper_geometry']
    # Required fields come from this recording. Do not substitute today's
    # deployment or invent dimensions for missing historical parameters.
    gripper = GripperGeometry(max_inner_gap_m=g['max_inner_gap_m'],
        jaw_clearance_each_side_m=g['width_safety_margin_per_side_m'],
        finger_size_xyz_m=np.asarray(g['finger_box_xyz_m'], dtype=float),
        palm_size_xyz_m=np.asarray(g['palm_box_xyz_m'], dtype=float),
        support_clearance_m=g.get('support_clearance_m', ANALYTICAL_SUPPORT_CLEARANCE_M))
    opening = module.load_opening_fit_clearance_config(g, gripper)
    enabled, config, merge = module.load_tabletop_geometry_config(remote, gripper, opening)
    recorded = load_geometry(case)
    arguments = {key: np.asarray(recorded[key],dtype=float) for key in (
        'object_points_base','obb_center_base','R_base_obb','obb_size_xyz_m',
        'support_point_base','support_normal_base')}
    baseline = generate_tabletop_proposals(**arguments, config=config)
    missing = dict(arguments, support_normal_base=np.zeros(3))
    fault = generate_tabletop_proposals(**missing, config=config)
    return dict(kind='production_geometry_component_replay', config=plain(config), enabled=enabled,
        gripper=plain(gripper), support_clearance_source=('recorded_parameter' if 'support_clearance_m' in g
            else 'unchanged production GripperGeometry analytical constant; matches remote constructor default'),
        baseline=plain(baseline), missing_support=plain(fault),
        missing_support_rejected=not fault.ok and fault.failure_code=='SUPPORT_PLANE_INVALID',
        injection=dict(layer='measured_geometry_input', field='support_normal_base',
            original=recorded['support_normal_base'], injected=[0.0,0.0,0.0],
            raw_rgbd_missing_pixels_injected=False, original_source_stamp_ns=recorded['source_stamp_ns']),
        scope=case['coverage']['geometry_scope'], source_ref=case['replay_geometry_ref'])


def callback_replay(case, rows, *, delay_ns=0, seed=20261104):
    params = read_json(case['params_ref'])['parameters']
    transport = ReplayTransport(params, min(r['bag_receive_ns'] for r in rows))
    # This is an explicit restoration of the recorded selection, not an
    # automatic-mode command or an invented selection generation.
    transport.set_recorded_parameter('/grasp_mode/selection', case['selection'])
    transport.install()
    try:
        module = original_module('_simulation_original_mode_task',
            'src/alicia_grasp_modes/scripts/mode_aware_grasp_task.py')
        transport.bind_module_clocks()
        node = module.ModeAwareGraspTaskNode()
        reset = node.reset_mode_cb(None)
        if not reset.success:
            raise ValueError('original reset refused recorded selection: ' + reset.message)
        configured_validity_sec = node._configured_target_observation_validity(transport.get_param('/grasp', {}))
        if delay_ns:
            # Select a delay beyond the unchanged, recorded production gate.
            # The injected value is explicit in the output, not a threshold edit.
            delay_ns = max(delay_ns, int(configured_validity_sec * 1000000000) + 1000000000)
        rng = random.Random(seed)
        schedule = []
        for row in rows:
            added = delay_ns + rng.randrange(200000001) if delay_ns and row['topic'] in DELAY_TOPICS else 0
            schedule.append((row['bag_receive_ns'] + added, row['index'], row, added))
        schedule.sort(key=lambda item:(item[0],item[1]))
        observations, delivered = [], Counter()
        schedule_digest = hashlib.sha256()
        for delivery_ns, index, row, added in schedule:
            schedule_digest.update(canonical(dict(index=index, bag_receive_ns=row['bag_receive_ns'],
                header_stamp_ns=row['header_stamp_ns'], delivery_ns=delivery_ns,
                payload_sha256=row['payload_sha256'])) + b'\n')
            if row['topic'] not in transport.subscribers:
                continue
            message = row['class']().deserialize(row['bytes'])
            message._connection_header = dict(callerid='/recorded_replay')
            transport.deliver(row['topic'], message, delivery_ns)
            delivered[row['topic']] += 1
            if row['topic'] == '/perception/object':
                retained = node.latest_obj
                observations.append(dict(index=index, source_stamp_ns=row['header_stamp_ns'],
                    bag_receive_ns=row['bag_receive_ns'], delivery_ns=delivery_ns,
                    injected_delay_ns=added, detected=bool(message.detected),
                    accepted_as_latest_object=retained is message,
                    retained_source_stamp_ns=(retained.header.stamp.to_nsec() if retained else None)))
        return dict(kind='production_task_callback_replay_with_in_memory_transport',
            task_class=type(node).__module__+'.'+type(node).__name__, reset_response=reset.message,
            subscribers=sorted(transport.subscribers), delivered=dict(delivered),
            observations=observations, publications=transport.publications,
            logs=transport.logs, unrecorded_boundary_calls=transport.calls,
            schedule_sha256=schedule_digest.hexdigest(), seed=seed, injected_delay_ns=delay_ns,
            production_object_validity_sec=configured_validity_sec,
            injected_jitter_ns=[0,200000000] if delay_ns else [0,0],
            source_and_bag_timestamps_rewritten=False, task_start_called=False,
            motion_execution=False, physical_simulation=False)
    finally:
        transport.close()


def run(case, output):
    verify_record(case)
    rows, evidence = read_events(case, output)
    historical = first_failure(rows, case)
    pipeline=[]
    for audit_ref in case.get('current_audit_refs',[]):
        audit=read_json(audit_ref)
        pipeline.append(dict(source_ref=audit_ref,source_stamp_ns=audit['snapshot_stamp_ns'],
            outcome=audit.get('outcome'),primary_failure=audit.get('pipeline_funnel',{}).get('primary_failure'),
            stage_counts=audit.get('pipeline_funnel',{}).get('stage_counts'),
            diagnostic_observation_failure=audit.get('diagnostic_observation_failure'),
            historical_audit_not_reexecuted=True))
    historical['pipeline_before_terminal']=pipeline
    historical['prior_round_latched_failures_excluded']=True
    write_new(output / 'historical_first_failure.json', historical)
    write_new(output / 'recorded_input_evidence.json', evidence)
    geometry_results, task_results, delayed_results = [], [], []
    for repetition in range(2):
        geometry = geometry_replay(case)
        task = callback_replay(case, rows)
        delayed = callback_replay(case, rows, delay_ns=5000000000)
        write_new(output / ('geometry_repeat_%d.json' % repetition), geometry)
        write_new(output / ('task_repeat_%d.json' % repetition), task)
        write_new(output / ('delay_repeat_%d.json' % repetition), delayed)
        geometry_results.append(digest(geometry)); task_results.append(digest(task)); delayed_results.append(digest(delayed))
    baseline_accepted = sum(o['accepted_as_latest_object'] for o in task['observations'])
    delay_accepted = sum(o['accepted_as_latest_object'] for o in delayed['observations'])
    assertions = dict(geometry_deterministic=len(set(geometry_results))==1,
        task_callback_deterministic=len(set(task_results))==1,
        delayed_callback_deterministic=len(set(delayed_results))==1,
        original_source_bytes_verified=evidence['bag_sha256_verified'],
        geometry_contract_valid=geometry['baseline']['failure_code']!='TABLETOP_GEOMETRY_INPUT_INVALID',
        support_missing_rejected=geometry['missing_support_rejected'],
        baseline_has_actual_admitted_objects=baseline_accepted>0,
        delay_reduces_admission=delay_accepted<baseline_accepted,
        no_unrecorded_boundary_calls=not task['unrecorded_boundary_calls'] and not delayed['unrecorded_boundary_calls'])
    result = dict(schema=1, case_id=case['id'], record_id=case['record_id'], historical_result='failure',
        historical_first_failure=historical, coverage=case['coverage'],
        replay_acceptance_passed=all(assertions.values()), assertions=assertions,
        actual_baseline_admitted_objects=baseline_accepted, delayed_admitted_objects=delay_accepted,
        geometry_sha256=geometry_results, task_sha256=task_results, delay_sha256=delayed_results,
        full_task_end_to_end_passed=False, mujoco_mj_step_executed=False, actual_grasp_success=False,
        open_items=['complete task execution/MoveIt/MuJoCo reserved for phase two',
            'support absence injected at geometry contract, not raw depth pixels',
            'historical first-failure message is evidence, not a re-executed terminal failure',
            'optional fused surface/inferred box and unrecorded parameter changes not restored'])
    write_new(output / 'case_result.json', result)
    print(json.dumps(dict(case=case['id'], passed=result['replay_acceptance_passed'], assertions=assertions),ensure_ascii=False),flush=True)
    return result


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--catalog',type=Path,required=True)
    parser.add_argument('--case',required=True)
    args=parser.parse_args()
    if os.environ.get('INTEGRATED_SANDBOX')!='1':
        raise RuntimeError('must use isolated launcher')
    output=Path(os.environ['SIMULATION_VALIDATION_OUTPUT'])
    case=next(c for c in load_catalog(args.catalog)['cases'] if c['id']==args.case)
    write_new(output/'case_input.json',dict(case=case,catalog_ref=reference(args.catalog)))
    try:
        result=run(case,output)
    except BaseException as exc:
        write_new(output/'replay_error.json',dict(type=type(exc).__name__,reason=str(exc),traceback=traceback.format_exc()))
        raise
    return 0 if result['replay_acceptance_passed'] else 1


if __name__=='__main__':
    raise SystemExit(main())
