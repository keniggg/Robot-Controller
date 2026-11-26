#!/usr/bin/env python3
"""Offline callback experiment with frozen real wire and explicit test context.

No ROS initialization, sockets, services, publishers, or physical actions.
The tested receiver is the existing inert integration fixture. Real recorded
selection/session/qualified request/phase/objects/masks/status/SDK messages
replace its station inputs. This reconstructs a contract boundary; it does
not claim to recover unrecorded production callback scheduling or private state.
"""
import argparse
from copy import deepcopy
import hashlib
import json
import socket
import sys
import time
import traceback
from pathlib import Path


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--worktree', required=True)
    parser.add_argument('--record', required=True)
    parser.add_argument('--status-window', required=True)
    parser.add_argument('--output', required=True)
    args = parser.parse_args()
    assert Path('/media/zhuyupei/SanStand').is_mount(), 'SanStand is not mounted'
    out = Path(args.output)
    assert str(out.resolve()).startswith('/media/zhuyupei/SanStand/')
    assert not out.exists(), 'use a new output path'
    root = Path(args.worktree).resolve()
    sys.path[:0] = [str(root/'src/alicia_grasp_modes/src'),
                   str(root/'src/alicia_flexible_grasp_supervisor/src'),
                   str(root/'src/alicia_grasp_modes/tests'),
                   str(root/'src/alicia_flexible_grasp_supervisor/tests')]
    import offline_guard
    offline_guard.pytest_configure(None)
    from _pytest.monkeypatch import MonkeyPatch
    import rosbag
    import numpy as np
    from std_msgs.msg import String
    from alicia_grasp_modes.station_compute_reacquisition import validate_station_pending_notice
    from alicia_grasp_modes.unknown_pending_identity import reference_binding
    from alicia_grasp_modes.observe_return_session import parse_session

    windows = json.loads(Path(args.status_window).read_text())
    pending = [r for r in windows if r['status']['state'] == 'station_measurement_pending']
    assert len(pending) == 6
    contract = deepcopy(pending[0]['status']['station_compute_wait'])
    binding = contract['binding']
    parent_ns = contract['source_ns']
    target_sources = {parent_ns, *(r['status']['source_stamp_ns'] for r in pending)}
    events, ready, session, request, phase, plan = [], {}, None, None, None, None
    topics = ['/perception/object', '/perception/object_mask',
              '/perception/unknown/detector_status', '/alicia_d/accepted_joint_states',
              '/grasp_mode/observe_return_session', '/grasp_mode/observe_return_measurement_request',
              '/grasp/near_field_phase', '/grasp_6d/plan_enriched']
    with rosbag.Bag(str(Path(args.record)/'keyframes.bag')) as bag:
        for topic, msg, stamp in bag.read_messages(topics=topics):
            ns = stamp.to_nsec()
            if topic in ('/perception/object', '/perception/object_mask'):
                if msg.header.stamp.to_nsec() not in target_sources:
                    continue
                kind = 'object' if topic == '/perception/object' else 'mask'
                events.append((ns, kind, deepcopy(msg)))
                if msg.header.stamp.to_nsec() == parent_ns:
                    ready[kind] = deepcopy(msg)
            elif topic == '/perception/unknown/detector_status':
                value = json.loads(msg.data)
                if value.get('source_stamp_ns') in target_sources:
                    events.append((ns, 'status', value))
                    if value['source_stamp_ns'] == parent_ns:
                        ready['status'] = deepcopy(value)
            elif topic == '/alicia_d/accepted_joint_states':
                if parent_ns-1_000_000_000 <= msg.header.stamp.to_nsec() <= pending[-1]['receipt_ns']:
                    events.append((ns, 'feedback', deepcopy(msg)))
            elif topic == '/grasp_mode/observe_return_session':
                session = json.loads(msg.data)
            elif topic == '/grasp_mode/observe_return_measurement_request':
                value = json.loads(msg.data)
                if value['state'] == 'qualified':
                    request = value
            elif topic == '/grasp/near_field_phase' and msg.active:
                phase = deepcopy(msg)
            elif topic == '/grasp_6d/plan_enriched' and msg.valid and msg.plan_id == binding['view_plan_id']:
                plan = deepcopy(msg)
    assert set(ready) == {'status', 'object', 'mask'} and all(x is not None for x in (session, request, phase, plan))
    # Reconstruct the consumer's completed local measurement proof using
    # its actual final object/mask/status, rather than the synthetic fixture's
    # qualified mask. This remains an explicit offline context premise.
    qualified_rows = {ns: {} for ns in request['source_stamps_ns']}
    qualified_receipts = []
    with rosbag.Bag(str(Path(args.record)/'keyframes.bag')) as bag:
        for topic, msg, stamp in bag.read_messages(topics=topics[:3]):
            if topic.endswith('detector_status'):
                value = json.loads(msg.data)
                source, kind = value.get('source_stamp_ns'), 'status'
            else:
                value = deepcopy(msg)
                source = msg.header.stamp.to_nsec()
                kind = 'object' if topic.endswith('/object') else 'mask'
            if source in qualified_rows:
                qualified_rows[source][kind] = value
                if source == request['source_stamps_ns'][-1]:
                    qualified_receipts.append(stamp.to_nsec())
    qualified_last = request['source_stamps_ns'][-1]
    assert set(qualified_rows[qualified_last]) == {'object', 'mask', 'status'}
    qualification_now = max(qualified_receipts)
    session = parse_session(session, binding['selection'], int(session['stamp_ns']))
    events.sort(key=lambda row: row[0])
    first_false_time = next(ns for ns, kind, value in events if kind == 'object' and not value.detected)
    # Pure validation uses the original wire, original clock, and original owner.
    pure = [dict(source_ns=r['status']['source_stamp_ns'], receipt_ns=r['receipt_ns'],
                 notice=validate_station_pending_notice(r['status'], contract=contract,
                     now_ns=r['receipt_ns'],
                     status_reference_binding=reference_binding(r['status'], binding['selection'])))
            for r in pending]
    cases = []
    for schedule in ('recorded_receipt_order', 'parent_status_after_first_false'):
        with MonkeyPatch().context() as patch:
            def no_connect(*_args, **_kwargs):
                raise AssertionError('offline only: socket connection forbidden')
            patch.setattr(socket.socket, 'connect', no_connect)
            from test_gen61_station_seed_wait import owners
            from test_remote_modes import module, base
            c = owners(patch)
            node = c.node
            now = [events[0][0]]
            base_ns = now[0]
            patch.setattr(module.rospy.Time, 'now', staticmethod(
                lambda: module.rospy.Time(now[0]//10**9, now[0]%10**9)))
            patch.setattr(time, 'monotonic', lambda: 100. + (now[0]-base_ns)/1e9)
            node._ros_source_clock_ns = lambda: now[0]
            node._reset_station_compute_wait()
            node._mode_selection = deepcopy(binding['selection'])
            c.params[module.SELECTION_PARAM] = deepcopy(binding['selection'])
            node.target_instance_epoch = binding['target_epoch']
            node._target_identity_generation = int(binding['target_track_id'].split('-')[0][1:])
            node.inference_coordinator.reset_target_epoch(node.target_instance_epoch)
            node._unknown_identity_pending = None
            node._unknown_identity_retired_selection = None
            node._unknown_identity_reference = None
            node._unknown_identity_objects.clear()
            node._unknown_identity_masks.clear()
            node._unknown_identity_status.clear()
            node._measurement_remote_request = deepcopy(request)
            node._measurement_remote_sources = None
            node._measurement_remote_admission = None
            node._measurement_remote_epoch_ns = binding['control_epoch_ns']
            node._measurement_remote_reference['binding'] = binding['reference_binding']
            node._measurement_remote_objects = {ns: deepcopy(row['object'])
                for ns, row in qualified_rows.items() if 'object' in row}
            node._measurement_remote_masks = {ns: deepcopy(row['mask'])
                for ns, row in qualified_rows.items() if 'mask' in row}
            node._measurement_remote_status = {ns: deepcopy(row['status'])
                for ns, row in qualified_rows.items() if 'status' in row}
            now[0] = qualification_now
            checked_sources = node._measurement_remote_check_source(
                qualified_rows[qualified_last]['status']['observation_measurement']['request'], qualified_last)
            assert checked_sources == request['source_stamps_ns']
            node._measurement_remote_sources = checked_sources
            now[0] = base_ns
            node._observe_return_session = deepcopy(session)
            node._observe_return_phase = 'observing_contact'
            node._observe_return_paused = False
            node._observe_return_prefix = deepcopy(plan)
            node._observe_return_origin_prefix = deepcopy(plan)
            node._observe_return_reached_retry = None
            node._observe_return_diagnostic_observation_only = False
            node._station_compute_task_state = 'PLAN_PREGRASP'
            node._station_compute_phase = deepcopy(phase)
            node.near_field_planning_active = True
            node.robot_execution_active = True
            node.latest_object = deepcopy(ready['object'])
            node.latest_object_time = module.rospy.Time.now()
            node.frames = base.SynchronizedRgbdBuffer()
            transitions, checks, failures, caught = [], [], [], []
            def exceptions(frame, event, arg):
                if event == 'exception' and frame.f_code.co_filename.endswith('station_compute_wait_remote.py'):
                    kind, error, _tb = arg
                    if issubclass(kind, (ValueError, KeyError, TypeError, AttributeError)):
                        caught.append(dict(now_ns=now[0], function=frame.f_code.co_name,
                            line=frame.f_lineno, error_type=kind.__name__, reason=str(error)))
                return exceptions
            original_advance = node._advance_target_instance_epoch
            original_retire = node._station_compute_retire
            def trace_advance(reason, preserve_identity=False):
                transitions.append(dict(now_ns=now[0], reason=reason, preserve_identity=preserve_identity,
                    before_phase=node._observe_return_phase,
                    station_registered=node._station_compute_reference is not None,
                    stack=[dict(function=f.name, file=f.filename, line=f.lineno)
                           for f in traceback.extract_stack(limit=16)]))
                return original_advance(reason, preserve_identity=preserve_identity)
            def trace_retire(reason):
                failures.append(dict(now_ns=now[0], reason=str(reason)))
                return original_retire(reason)
            patch.setattr(node, '_advance_target_instance_epoch', trace_advance)
            patch.setattr(node, '_station_compute_retire', trace_retire)
            scheduled = []
            for receipt, kind, value in events:
                execution = receipt
                if (schedule == 'parent_status_after_first_false' and kind == 'status'
                        and value['source_stamp_ns'] == parent_ns):
                    execution = first_false_time+1_000_000
                scheduled.append((execution, receipt, kind, value))
            scheduled.sort(key=lambda row: (row[0], row[1]))
            for execution, receipt, kind, value in scheduled:
                now[0] = execution
                c.clock[0] = execution/1e9
                sys.settrace(exceptions)
                try:
                    if kind == 'feedback':
                        node._station_compute_feedback_ingress_cb(deepcopy(value))
                    elif kind == 'status':
                        node._silhouette_source_status_cb(String(data=json.dumps(value)))
                    else:
                        getattr(node, kind+'_cb')(deepcopy(value))
                finally:
                    sys.settrace(None)
                if kind != 'feedback':
                    checks.append(dict(kind=kind, recorded_receipt_ns=receipt, execution_ns=execution,
                        source_ns=value['source_stamp_ns'] if kind == 'status' else value.header.stamp.to_nsec(),
                        registered=node._station_compute_reference is not None,
                        pending=node._station_compute_pending, retired=node._station_compute_retired,
                        target_epoch=node.target_instance_epoch, phase=node._observe_return_phase,
                        station_scope=node._station_compute_scope(), selection_current=node._selection_is_current(),
                        initial_classification=getattr(node, '_station_initial_pending', None) is not None,
                        current_geometry_valid=getattr(node.latest_object_geometry, 'valid', False),
                        preview_valid=getattr(node.latest_preview_rich_plan, 'valid', False)))
            cases.append(dict(schedule=schedule, transitions=transitions, station_retire_reasons=failures,
                checks=checks, final_phase=node._observe_return_phase,
                final_target_epoch=node.target_instance_epoch,
                final_registered=node._station_compute_reference is not None,
                final_pending=node._station_compute_pending, final_retired=node._station_compute_retired,
                caught_validation_exceptions=caught))
    source_paths = ['src/alicia_grasp_modes/src/alicia_grasp_modes/station_compute_wait_remote.py',
                    'src/alicia_grasp_modes/src/alicia_grasp_modes/observe_return_remote.py',
                    'src/alicia_grasp_modes/src/alicia_grasp_modes/unknown_pending_identity.py',
                    'src/alicia_flexible_grasp_supervisor/scripts/remote_grasp6d_node.py',
                    'src/alicia_grasp_modes/tests/test_gen61_station_seed_wait.py']
    result = dict(schema=1, diagnostic_only=True, execution_authorized=False,
        replay_kind='real_wire_existing_inert_fixture_context_explicit_scheduling_counterfactual',
        limitations=['Production private reference state and callback lock schedules were not recorded.',
                     'The fixture starts in observing_contact; this does not prove production reached that internal phase.',
                     'The alternate schedule changes only parent READY status callback execution time.',
                     'No frame is created, changed, requalified or submitted to a robot.'],
        source_sha256={p:hashlib.sha256((root/p).read_bytes()).hexdigest() for p in source_paths},
        script_sha256=hashlib.sha256(Path(__file__).read_bytes()).hexdigest(),
        record=str(Path(args.record).resolve()),
        pure_original_pending_validation=pure, parent_contract=contract,
        local_qualification=dict(source_stamps_ns=request['source_stamps_ns'],
            actual_join_checked_at_ns=qualification_now, sources_revalidated=True,
            final_source_received_topics=sorted(qualified_rows[qualified_last])),
        first_false_recorded_receipt_ns=first_false_time, cases=cases)
    out.write_text(json.dumps(result, ensure_ascii=False, indent=2)+'\n')
    print(json.dumps(dict(output=str(out), sha256=hashlib.sha256(out.read_bytes()).hexdigest(),
        cases=[dict({k:v for k,v in c.items() if k not in ('checks','transitions')}, transition_count=len(c['transitions']))
               for c in cases]), ensure_ascii=False))


if __name__ == '__main__':
    main()
