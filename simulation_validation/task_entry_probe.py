"""Call the unchanged production task entry with genuine recorded virtual input.

This is an entry/readiness probe, not a task simulator. No successful service,
accepted driver feedback, actuation confirmation or execution plan is invented.
The automatic-mode input is a process-local operator choice, never a ROS command.
"""
import argparse
import json
import os
from pathlib import Path
import time

from .evidence import reference, write_new, plain
from .replay import original_module
from .transport import ReplayTransport, UnavailableBoundary
from .unknown_packet import load_packet


def probe(parameters, meta, arrays, automatic):
    from sensor_msgs.msg import JointState
    from alicia_flexible_grasp_supervisor.srv import StartGraspRequest

    transport = ReplayTransport(parameters, meta['stamp_ns'])
    selection = dict(mode='unknown', strategy='observe_return', generation=1,
                     stamp_ns=meta['stamp_ns'])
    transport.set_recorded_parameter('/grasp_mode/selection', selection)
    if automatic:
        transport.set_recorded_parameter('/gui/joint_direct_mode', False)
    transport.install()
    response = None
    boundary = None
    try:
        module = original_module('_simulation_original_mode_task',
            'src/alicia_grasp_modes/scripts/mode_aware_grasp_task.py')
        transport.bind_module_clocks()
        node = module.ModeAwareGraspTaskNode()
        reset = node.reset_mode_cb(None)
        if not reset.success:
            raise RuntimeError('original mode reset rejected: ' + reset.message)
        feedback = JointState()
        feedback.header.stamp = transport.rospy.Time(meta['stamp_ns'] // 10**9,
                                                     meta['stamp_ns'] % 10**9)
        # Do not label these as sdk_measured or publish accepted driver evidence.
        feedback.header.frame_id = 'mujoco_measured'
        feedback.name = list(meta['joint_names'])
        feedback.position = arrays['joint_positions'].tolist()
        transport.deliver('/joint_states', feedback, meta['stamp_ns'])
        request = StartGraspRequest()
        request.execute = True
        request.plan_id = ''  # There is no committed plan. Do not fabricate one.
        try:
            response = node.start_cb(request)
        except UnavailableBoundary as exc:
            boundary = str(exc)
        status = dict(success=bool(response.success), message=response.message) if response else None
        return dict(operator_automatic_mode=automatic,
            operator_input_delta=({'/gui/joint_direct_mode': False} if automatic else {}),
            selection=selection, reset_response=dict(success=reset.success, message=reset.message),
            start_response=status, stopped_at_unimplemented_boundary=boundary,
            task_class=type(node).__module__ + '.' + type(node).__name__,
            source_stamp_ns=meta['stamp_ns'], task_clock_ns=transport.now_ns,
            clock_scope='frozen sensor timestamp; deterministic entry replay, not live progression',
            joint_feedback_frame=feedback.header.frame_id,
            latest_task_joint_positions=(list(node.latest_joint_state.position)
                                         if node.latest_joint_state else None),
            initial_preflight_receipt=plain(node._initial_preflight_attempt),
            actuation_status=node.latest_actuation_status,
            service_calls=transport.calls, publications=transport.publications, logs=transport.logs,
            task_stage=node.stage, task_active=node.active,
            safety_gate_parameters_changed=False, execution_services_implemented=False,
            real_mj_step_calls=0, full_task_end_to_end=False, grasp_success=None)
    finally:
        transport.close()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--packet', type=Path, required=True)
    parser.add_argument('--configuration-record', type=Path, required=True)
    args = parser.parse_args()
    if os.environ.get('INTEGRATED_SANDBOX') != '1':
        raise RuntimeError('kernel isolation required')
    output = Path(os.environ['SIMULATION_VALIDATION_OUTPUT'])
    meta, arrays = load_packet(args.packet)
    parameters = json.loads(args.configuration_record.read_bytes())['parameters']
    config = dict(schema=1, source=reference(Path(__file__)),
        parameter_record=reference(args.configuration_record),
        sensor=reference(args.packet/'sensor.json'),
        source_manifest=reference(os.environ['INTEGRATED_SOURCE_MANIFEST']),
        trials=['recorded_operator_mode', 'isolated_operator_requests_automatic'],
        gate_overrides={}, committed_plan_provided=False,
        actuation_confirmation_provided=False, accepted_sdk_feedback_provided=False,
        scope='invoke production start/reset; stop on first unchanged gate or absent service',
        historical_calibration_status_is_not_new_nominal_camera_acceptance=True)
    write_new(output/'configuration_criteria.json', config)
    started = time.monotonic()
    rows = [probe(parameters, meta, arrays, automatic) for automatic in (False, True)]
    report = dict(schema=1, kind='unchanged_production_task_entry_probe',
        source_run_id=meta['run_id'], sources=config, cases=rows,
        task_start_invocations=len(rows),
        accepted_starts=sum(bool(r['start_response'] and r['start_response']['success']) for r in rows),
        real_mj_step_calls=0, full_task_trials=0, grasp_trials=0,
        hardware_connected=False, ros_master_connected=False, safety_gates_changed=False,
        wall_sec=time.monotonic()-started)
    write_new(output/'results.json', report)
    (output/'events.jsonl').write_text(''.join(json.dumps(dict(event='production_start_returned',
        automatic=r['operator_automatic_mode'], source_stamp_ns=r['source_stamp_ns'],
        response=r['start_response'], boundary=r['stopped_at_unimplemented_boundary']))+'\n' for r in rows))
    (output/'trajectory.jsonl').write_text('')
    (output/'analysis_summary.md').write_text(
        '实际调用未修改的 ModeAwareGraspTaskNode.start_cb；只验启动入口，未执行抓取。\n\n'
        + '\n'.join('- '+json.dumps(r['start_response'],ensure_ascii=False) for r in rows)
        + '\n\n关节来自真实 mj_step 录制，保留原时戳并标为 mujoco_measured；'
        '未伪造 SDK 实测、驱动确认、已提交计划或执行服务成功。\n')
    print(json.dumps(dict(task_start_invocations=len(rows),
        responses=[r['start_response'] for r in rows], full_task_trials=0),ensure_ascii=False))


if __name__ == '__main__':
    main()
