"""Three frozen main-speed counterfactuals on the recorded R1187 path.

One isolated native IPTP process, exactly three retimes, original Python
timing and support guards; zero physics and no live execution authority.
"""
import argparse
import ast
from copy import deepcopy
from dataclasses import fields
import hashlib
import io
import json
import os
from pathlib import Path
import sys
from types import SimpleNamespace as NS

W = Path('/home/zhuyupei/alicia_wa_full/.worktrees/protocol-v3-upgrade')
C = Path('/home/zhuyupei/ssd_data/实验记录/Robot-Controller/maintenance/'
         'simulation_supplement_completion_20261109T041430Z')
P = C/'link_r1185/experiments/gpu_render_task_r1187/physics'
HELPER = W/'.runtime/simulation_resume_r1017/speed_clearance_r1191.py'
PLAN = C/'speed_clearance_plan_r1190/criteria.json'


def require(value, reason):
    if not value:
        raise ValueError(reason)


def wire(message):
    stream = io.BytesIO()
    message.serialize(stream)
    return stream.getvalue()


def worker(output, helper_sha, plan_sha):
    require(os.environ.get('INTEGRATED_SANDBOX') == '1' and
            os.readlink('/proc/self/ns/net') != os.environ.get('INTEGRATED_HOST_NET_NS'),
            'network-denied kernel isolation required')
    import numpy as np
    import rospy
    from simulation_validation.evidence import reference, checked_path, write_new, plain
    from simulation_validation.native_moveit import NativeMoveIt
    from simulation_validation.native_commander import trajectory
    from simulation_validation.transport import parameter_tree
    from alicia_flexible_grasp_supervisor.srv import CheckContactSequenceRequest
    from alicia_flexible_grasp.robot.moveit_planner import MoveItPlanner
    from alicia_flexible_grasp.robot.following_model import SourceBiasModel, validate_source_bias_model
    from alicia_flexible_grasp.robot.physical_reference_contract import physical_plan_from_wire
    from alicia_flexible_grasp.robot.contact_sequence_precheck import contact_precheck_gripper
    from alicia_flexible_grasp.robot.observation_path_guard import (
        FrozenObservationScene, SerialUrdfFk, observation_following_support_bound, wire_digest,
        validate_observation_trajectory_velocity)
    from alicia_flexible_grasp.robot.observation_tracking_contract import (
        validate_command_derivatives, tracking_contract_candidates, qualify_contract_path)

    output = Path(output)
    require(reference(HELPER)['sha256'] == helper_sha and reference(PLAN)['sha256'] == plan_sha,
            'prepared helper or frozen plan changed')
    plan = json.loads(PLAN.read_bytes())
    checked_path(plan['source_manifest']); checked_path(plan['failed_runtime']); checked_path(plan['authorization'])
    variants = plan['variants']
    require([(v['velocity_scaling'],v['joint346_cap_rad_s']) for v in variants] ==
            [(.2,.02),(.4,.04),(.8,.08)] and plan['physical_steps'] == 0 and
            plan['maximum_diagnostic_parameter_variants'] == 3, 'undeclared diagnostic points')
    messages = P/'production_graph/messages.jsonl'
    failures = []
    for number,line in enumerate(messages.read_text().splitlines(),1):
        row = json.loads(line)
        if row.get('topic') == '/grasp/task_event':
            event = json.loads(row['data'])
            if event.get('event_seq') == 15 and event.get('state') == 'FAILED':
                failures.append((number,json.loads(event['message'].split('failed: ',1)[1])))
    require(len(failures) == 1, 'unique recorded pregrasp failure required')
    failure_line, failure = failures[0]
    recorded_guard = ast.literal_eval(failure['reason'].split('JOINT_PROBE_FAILED: ',1)[1])
    require(recorded_guard['failure_location'] == 'goal' and
            recorded_guard['reason'] == 'joint error box contains insufficient support clearance',
            'not the frozen first support rejection')
    queries = P/'production_graph/native_moveit/queries.jsonl'
    query_rows = [json.loads(line) for line in queries.read_text().splitlines()]
    selected = [row for row in query_rows if row['sequence'] == 4440]
    require(len(selected) == 1, 'unique recorded native retime required')
    query = selected[0]
    require(query['request']['operation'] == 'retime' and query['result']['solved'] is True and
            len(query['request']['path']) == 2 and query['request']['objects'] == [] and
            query['request']['velocity_scaling'] == .8 and query['request']['acceleration_scaling'] == .3,
            'recorded main retime differs')
    provenance_path = P/'production_graph/native_moveit/provenance.json'
    provenance = json.loads(provenance_path.read_bytes())
    parameter_path = checked_path(provenance['parameters'])
    params = json.loads(parameter_path.read_bytes())['parameters']
    tree = parameter_tree(params)
    constraints = tree['alicia_controller']['constraints']
    stop = params['/alicia_controller/stop_trajectory_duration']
    request_path = P/'production_graph/planning_diagnostics/00581_request.bin'
    request = CheckContactSequenceRequest().deserialize(request_path.read_bytes())
    scene = FrozenObservationScene.from_contact_plan(request.plan)
    require(scene.digest == failure['plan_sha256'] and request.plan.plan_id == failure['plan_id'],
            'recorded contact plan does not bind failed scene')
    model_fields = deepcopy(failure['physical_reference_episode']['model'])
    for field in ('joint_names','source_sdk_positions_rad','source_accepted_positions_rad','bias_rad','source_bias_limit_rad'):
        model_fields[field] = tuple(model_fields[field])
    model = validate_source_bias_model(SourceBiasModel(**model_fields))
    names = tuple(query['result']['joint_names'])
    fk = SerialUrdfFk(params['/robot_description'],names)
    require(fk.model_sha256 == model.model_sha256 == failure['model_sha256'], 'model binding differs')
    gripper = contact_precheck_gripper(tree['grasp_6d']['remote']['gripper_geometry'])
    opening = failure['source_sample']['accepted_gripper_opening_m']
    require(opening == 2.*query['request']['right_finger_position_m'] == .05, 'recorded aperture differs')
    def hold(values):
        return NS(positions=list(values), velocities=[0.]*6, accelerations=[0.]*6)
    physical_hold = hold(recorded_guard['start_support']['goal_joint_positions_rad'])
    # Both original controller-reference callsites use the completed raw
    # command, while the captured SDK sample only defines the planning start.
    # Recover the wire reference from the actual physical-guard reference and
    # frozen bias, then independently bind it to the prior observation goal.
    timing_hold = hold((np.asarray(physical_hold.positions)+np.asarray(model.bias_rad)).tolist())
    prior = [row for row in query_rows if row['sequence'] == 22]
    require(len(prior) == 1 and prior[0]['request']['operation'] == 'retime' and
            prior[0]['result']['solved'] is True and
            timing_hold.positions == prior[0]['result']['points'][-1]['positions'],
            'raw completed controller reference differs from the prior observation endpoint')
    execution_events_path = P/'production_graph/virtual_execution/events.jsonl'
    execution_events = [json.loads(line) for line in execution_events_path.read_text().splitlines()]
    accepted = [row for row in execution_events if row['event'] == 'action_accepted']
    require(len(accepted) == 3, 'expected three completed actions before this rejection')
    terminal = [row for row in execution_events if row['event'] == 'action_terminal' and
                row['goal_id'] == accepted[-1]['goal_id']]
    require(len(terminal) == 1 and terminal[0]['state'] == 3 and terminal[0]['error_code'] == 0,
            'prior observation action did not finish successfully')
    hold_provenance = dict(source='actual final guard physical reference plus captured frozen bias',
        independent_prior_native_endpoint_sequence=22, prior_action_accepted=accepted[-1],
        prior_action_terminal=terminal[0],
        original_provider_source=reference(W/'src/alicia_flexible_grasp_supervisor/scripts/motion_gateway_node.py'),
        timing_provider='_configure_controller_reference_guard -> _controller_reference_for_execution',
        guard_provider='_observation_controller_hold -> _controller_reference_for_execution',
        sdk_sample_used_as_controller_hold=False, live_ownership_recreated=False)
    require(query['request']['path'][0] == failure['source_sample']['sdk_positions_rad'] and
            query['request']['path'][-1] == failure['command_goal_positions_rad'], 'recorded endpoints differ')
    original_geometry = deepcopy(query['request']['path'])
    rows = []
    native = NativeMoveIt(checked_path(provenance['build']), parameter_path, output/'native_retime', provenance['seed'])
    try:
        # Reproduction precedes either counterfactual. No adaptive extra point.
        for variant in reversed(variants):
            vscale, cap = variant['velocity_scaling'], variant['joint346_cap_rad_s']
            planner = MoveItPlanner.__new__(MoveItPlanner)
            for key in ('retime_enabled','acceleration_scaling','min_duration_sec',
                        'start_tolerance_rad','max_joint_velocity_rad_s'):
                setattr(planner,'strict_execution_'+key,params['/robot/strict_execution_'+key])
            planner.strict_execution_velocity_scaling = vscale
            planner.strict_execution_joint_velocity_limits_rad_s = {'Joint3':cap,'Joint4':cap,'Joint6':cap}
            planner.strict_collinear_timing_enabled = False
            planner.observation_smooth_timing_enabled = False
            planner.controller_reference_guard_required = True
            planner.observation_tracking_contract_required = True
            native_calls = []
            def retime(_state, incoming, *, velocity_scaling_factor, acceleration_scaling_factor):
                require(not native_calls, 'only one native retime per declared variant')
                require([list(p.positions) for p in incoming.joint_trajectory.points] == original_geometry,
                        'native retime geometry changed')
                command = deepcopy(query['request'])
                command.update(velocity_scaling=velocity_scaling_factor,
                               acceleration_scaling=acceleration_scaling_factor)
                result = native.query(command,timeout=8.)
                require(result.get('solved') is True and
                        [p['positions'] for p in result['points']] == original_geometry,
                        'native retime rejected or changed path')
                native_calls.append(dict(request=command,result=result))
                return trajectory(result,NS(rospy=rospy))
            planner.robot = NS(get_current_state=lambda:NS())
            planner.manipulator = NS(retime_trajectory=retime,
                get_current_joint_values=lambda:list(query['request']['start']))
            source = trajectory(query['result'],NS(rospy=rospy))
            timed, error = planner._retime_strict_execution_plan(source)
            require(timed is not None and not error.startswith('strict execution failed'),
                    'original strict retiming failed: '+error)
            timed, evidence, error = planner._prepare_controller_reference_timing(timed,bound_reference=timing_hold)
            require(timed is not None and evidence is not None and not error,
                    'original controller bridge timing failed: '+error)
            require([list(p.positions) for p in timed.joint_trajectory.points] == original_geometry,
                    'original timing changed frozen endpoint geometry')
            physical = physical_plan_from_wire(timed,model)
            require(list(physical.joint_trajectory.points[-1].positions) ==
                    recorded_guard['goal_support']['goal_joint_positions_rad'], 'physical goal changed')
            derivatives = validate_command_derivatives(physical,physical_hold)
            contracts = tracking_contract_candidates(constraints,names,stop,command_bounds=derivatives)
            tightest = contracts[-1]
            require(tightest['path_position_tolerance_rad'] == [.035]*6, 'original tightest tolerance differs')
            goal_support = observation_following_support_bound(fk,physical.joint_trajectory.points[-1].positions,
                tightest['joint_error_bounds_rad'],scene.normal,scene.offset,gripper,opening)
            row = dict(variant=variant, native_retime=native_calls[0],
                source_controller_timing=plain(planner._last_controller_reference_audit),
                timing_hold=vars(timing_hold), actual_guard_hold=vars(physical_hold),
                controller_hold_provenance=hold_provenance,
                wire_sha256=wire_digest(timed), physical_sha256=wire_digest(physical),
                trajectory_duration_sec=timed.joint_trajectory.points[-1].time_from_start.to_sec(),
                command_derivatives=derivatives, tightest_original_contract=tightest,
                goal_support=goal_support, full_curve_guard=None,
                native_acceleration_scaling_unchanged=True, geometry_unchanged=True,
                source_bias_unchanged=True, physical_steps=0, execution_authorized=False)
            (output/('wire_%02d.bin'%round(cap*100))).write_bytes(wire(timed))
            (output/('physical_%02d.bin'%round(cap*100))).write_bytes(wire(physical))
            if cap == .08:
                old = recorded_guard['goal_support']
                row['reproduction'] = dict(
                    wire_sha_exact=row['wire_sha256']==failure['selected_path_prediction']['command']['trajectory_sha256'],
                    physical_sha_exact=row['physical_sha256']==recorded_guard['trajectory_sha256'],
                    duration_exact=row['trajectory_duration_sec']==failure['execution_timing']['trajectory_duration_sec']==47.94533672,
                    bound_max_abs_error=max(abs(a-b) for a,b in zip(tightest['joint_error_bounds_rad'],old['joint_error_bounds_rad'])),
                    nominal_clearance_abs_error=abs(goal_support['nominal_minimum_support_clearance_m']-old['nominal_minimum_support_clearance_m']),
                    counterexample_clearance_abs_error=(abs(goal_support['counterexample_model_clearance_m']-old['counterexample_model_clearance_m'])
                        if 'counterexample_model_clearance_m' in goal_support else None),
                    reason_equal=goal_support.get('reason')==old['reason'])
                reproduced = row['reproduction']
                write_new(output/'reproduction_4x.json',row)
                require(reproduced['wire_sha_exact'] and reproduced['physical_sha_exact'] and reproduced['duration_exact'] and
                        reproduced['bound_max_abs_error'] <= 1e-10 and
                        reproduced['nominal_clearance_abs_error'] <= 1e-12 and
                        reproduced['counterexample_clearance_abs_error'] is not None and
                        reproduced['counterexample_clearance_abs_error'] <= 1e-10 and reproduced['reason_equal'],
                        'original 4x trajectory bytes/bounds/goal rejection not reproduced; no counterfactual interpretation')
            if goal_support['ok']:
                row['full_curve_guard'] = qualify_contract_path(physical,physical_hold,scene,fk,gripper,
                    opening,constraints,stop,trajectory_stop_reserve=True)
            else:
                row['full_curve_guard_not_run_reason'] = 'necessary tightest original goal support guard rejected'
            rows.append(row)
            write_new(output/('variant_%02d.json'%round(cap*100)),row)
    finally:
        native.close()
    require(len(rows) == 3 and native.sequence == 3, 'finite comparison did not contain exactly three retimes')
    result = dict(schema=1,kind='recorded_main_speed_stopping_support_counterfactual',
        plan=reference(PLAN),helper=reference(HELPER),source_manifest=plan['source_manifest'],
        inputs=[reference(p) for p in (messages,queries,provenance_path,parameter_path,request_path,execution_events_path)],
        failure_message_line=failure_line,source_native_query_sequence=4440,
        controller_hold_provenance=hold_provenance,
        original_failure=failure,scene_digest=scene.digest,frozen_bias=plain(model),
        variants=sorted(rows,key=lambda r:r['variant']['joint346_cap_rad_s']),
        physical_steps=0,complete_task_trials=0,hardware_connected=False,execution_authorized=False,
        private_truth_used=False,lift_tested=False,production_modified=False,
        live_ARM_request_replayed=False,live_reference_ownership_recreated=False,
        scope='original native timing and necessary goal/support then original full-curve guard only; no physical tracking acceptance')
    write_new(output/'results.json',result)


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output',type=Path,default=C/'speed_clearance_r1191')
    args=parser.parse_args()
    sys.path.insert(0,str(W))
    from simulation_validation.isolation import run_isolated
    from simulation_validation.evidence import checked_path,reference
    plan=json.loads(PLAN.read_bytes())
    source=HELPER.read_text().split('\nif __name__ ==')[0]
    source+='\nworker(%r,%r,%r)\n'%(str(args.output),reference(HELPER)['sha256'],reference(PLAN)['sha256'])
    result=run_isolated(args.output,checked_path(plan['source_manifest']),['-c',source],
                        cpus=[4,5],timeout_sec=300,backend='ssd')
    print(json.dumps(result,ensure_ascii=False))
    require(result['passed'] is True,'isolated speed-clearance diagnostic failed')


if __name__ == '__main__':
    main()
