"""Two-query conditional continuation of R1050 contact planning, no motion.

The first native retiming must reproduce the recorded nominal bytes exactly.
Only then may a new, explicitly conditional shifted-path retiming run. Every
input remains historical; no live sample, provider ownership, collision-service
receipt, measured response, or task completion is manufactured.
"""
import argparse
from copy import deepcopy
from dataclasses import fields
import hashlib
import io
import json
import os
from pathlib import Path
import sys
import time
import traceback
from types import SimpleNamespace as NS

WORKSPACE=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(WORKSPACE))


def sha(raw):return hashlib.sha256(raw).hexdigest()


def wire(message):
    stream=io.BytesIO();message.serialize(stream);return stream.getvalue()


def point_fields(point):
    return dict(positions=list(point.positions),velocities=list(point.velocities),
        accelerations=list(point.accelerations),time_from_start_ns=point.time_from_start.to_nsec())


def outcome(function,*args,**kwargs):
    started=time.monotonic()
    try:return dict(returned=True,value=function(*args,**kwargs),wall_sec=time.monotonic()-started)
    except Exception as error:
        result=dict(returned=False,type=type(error).__name__,reason=str(error),
                    wall_sec=time.monotonic()-started)
        if hasattr(error,'audit'):result['audit']=error.audit
        return result


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--plan',type=Path,required=True)
    parser.add_argument('--output',type=Path,required=True)
    args=parser.parse_args()
    if os.environ.get('INTEGRATED_SANDBOX')!='1':raise RuntimeError('kernel isolation required')
    if os.environ.get('INTEGRATED_HOST_NET_NS')==os.readlink('/proc/self/ns/net'):
        raise RuntimeError('host network namespace forbidden')
    from simulation_validation.evidence import checked_path,reference,write_new,plain
    from simulation_validation.native_moveit import NativeMoveIt
    from simulation_validation.native_commander import trajectory
    from simulation_validation.transport import parameter_tree
    import numpy as np
    import rospy
    from control_msgs.msg import JointTrajectoryControllerState
    from alicia_flexible_grasp_supervisor.msg import Grasp6DPlan
    from alicia_flexible_grasp.robot.contact_linear_compensation import compensate_cartesian_path
    from alicia_flexible_grasp.robot.moveit_planner import MoveItPlanner
    from alicia_flexible_grasp.robot.following_model import SourceBiasModel,validate_source_bias_model
    from alicia_flexible_grasp.robot.physical_reference_contract import physical_reference_from_wire
    from alicia_flexible_grasp.robot.observation_path_guard import (
        FrozenObservationScene,SerialUrdfFk,validate_observation_trajectory,
        analyze_observation_trajectory_velocity,validate_observation_trajectory_velocity)
    from alicia_flexible_grasp.grasp.gripper_geometry import GripperGeometry

    criteria=json.loads(args.plan.read_bytes())
    if (criteria['maximum_native_queries']!=2 or criteria['maximum_cartesian_searches']!=0
            or criteria['physical_steps']!=0 or criteria['network_requests']!=0
            or criteria['absolute_wall_sec']!=180):
        raise ValueError('finite frozen component scope differs')
    bound=Path(os.environ['SIMULATION_VALIDATION_OUTPUT']).resolve()
    output=args.output.resolve()
    if output!=bound and bound not in output.parents:raise ValueError('output escapes owned isolated root')
    output.mkdir(parents=True,exist_ok=True)
    native=None;started=time.monotonic();stage='bound_inputs'
    result=dict(schema=1,kind='conditional_contact_shifted_planning_component',
        plan=reference(args.plan),conditional_computation=True,recorded_history_recreated=False,
        original_live_sample_recreated=False,original_current_reference_provider_invoked=False,
        original_gateway_completed_reference_snapshot='not_retained',
        source_model_provides_only_original_sample_fields_required_by_pure_compensation=True,
        original_contact_command_collision_service_check_replayed=False,
        native_dense_self_collision_check_does_not_replace_original_service_check=True,
        automatic_retry=False,native_queries_attempted=0,cartesian_searches=0,
        hardware_connected=False,network_requests=0,physical_steps=0,
        execution_authorized=False,simulation_phase_success=False,lift_tested=False)
    def save_bytes(name,message):
        raw=wire(message);path=output/name
        with path.open('xb') as stream:stream.write(raw)
        if path.read_bytes()!=raw:raise OSError('serialized trajectory readback differs')
        return reference(path)
    def budget():
        if time.monotonic()-started>=criteria['absolute_wall_sec']:
            raise TimeoutError('conditional component absolute wall budget')
    try:
        original_plan_path=checked_path(criteria['recorded_plan'])
        original_plan=json.loads(original_plan_path.read_bytes())
        query_path=checked_path(criteria['queries']);selected={}
        with query_path.open('rb') as stream:
            for line in stream:
                row=json.loads(line)
                if row['sequence'] in (8661,8739):
                    if row['sequence'] in selected:raise ValueError('native query sequence duplicated')
                    selected[row['sequence']]=(line,row)
        if set(selected)!={8661,8739}:raise ValueError('original Cartesian/retiming input missing')
        cartesian=selected[8661][1];recorded=selected[8739][1]
        if cartesian['request']['operation']!='cartesian' or recorded['request']['operation']!='retime':
            raise ValueError('recorded native operation differs')
        if (recorded['request']['objects']!=[] or recorded['request']['velocity_scaling']!=.2
                or recorded['request']['acceleration_scaling']!=.3):
            raise ValueError('original retiming collision/scaling contract differs')
        pre_nominal=trajectory(cartesian['result'],NS(rospy=rospy))
        nominal_recorded=trajectory(recorded['result'],NS(rospy=rospy))
        expected=original_plan['exact_retimed_trajectory_sha256']
        if sha(wire(nominal_recorded))!=expected:raise ValueError('recorded nominal byte hash differs')
        if recorded['request']['path']!=[list(p.positions) for p in pre_nominal.joint_trajectory.points]:
            raise ValueError('pre-compensation Cartesian path does not match original nominal retiming')
        binding_path=checked_path(criteria['inputs']);binding=json.loads(binding_path.read_bytes())
        inputs=binding_path.parent;model_record=binding['failure']['physical_reference_episode']['model']
        model_values={field.name:model_record[field.name] for field in fields(SourceBiasModel)}
        for key in ('joint_names','source_sdk_positions_rad','source_accepted_positions_rad',
                    'bias_rad','source_bias_limit_rad'):model_values[key]=tuple(model_values[key])
        model=validate_source_bias_model(SourceBiasModel(**model_values))
        sample=dict(model_sha256=model.model_sha256,epoch_ns=model.epoch_ns,
            joint_names=list(model.joint_names),sdk_positions_rad=list(model.source_sdk_positions_rad),
            accepted_positions_rad=list(model.source_accepted_positions_rad),
            sdk_stamp_ns=model.source_sdk_stamp_ns,accepted_stamp_ns=model.source_accepted_stamp_ns)
        controller_path=inputs/'controller_state.bin';controller_raw=controller_path.read_bytes()
        if sha(controller_raw)!=binding['wire_sha256']:raise ValueError('controller wire source differs')
        controller=JointTrajectoryControllerState();controller.deserialize(controller_raw)
        names=tuple(pre_nominal.joint_trajectory.joint_names)
        if (tuple(controller.joint_names)!=names or names!=model.joint_names
                or controller.header.stamp.to_nsec()!=binding['header_stamp_ns']
                or binding['epoch_ns']!=model.epoch_ns):raise ValueError('controller binding differs')
        wire_hold=deepcopy(controller.desired)
        if max(abs(a-b) for a,b in zip(wire_hold.positions,model.source_sdk_positions_rad))>1e-12:
            raise ValueError('recorded controller wire hold and source model differ')
        physical_hold=physical_reference_from_wire(wire_hold,model,names)
        plan_binding_path=inputs/'contact_plan_binding.json'
        plan_binding=json.loads(plan_binding_path.read_bytes());contact_path=inputs/'contact_plan.bin'
        contact_raw=contact_path.read_bytes()
        if sha(contact_raw)!=plan_binding['wire_sha256']:raise ValueError('rich contact plan differs')
        contact=Grasp6DPlan();contact.deserialize(contact_raw)
        if contact.plan_id!=binding['failure']['plan_id'] or wire(contact)!=contact_raw:
            raise ValueError('rich contact plan identity or roundtrip differs')
        scene=FrozenObservationScene.from_contact_plan(contact)
        provenance_path=checked_path(criteria['native_provenance'])
        provenance=json.loads(provenance_path.read_bytes())
        build_path=checked_path(provenance['build']);parameter_path=checked_path(provenance['parameters'])
        parameters=json.loads(parameter_path.read_bytes())['parameters'];tree=parameter_tree(parameters)
        def param(name,default=None):
            value=tree
            try:
                for part in name.strip('/').split('/'):value=value[part]
                return deepcopy(value)
            except (KeyError,TypeError):return default
        fk=SerialUrdfFk(param('/robot_description'),names)
        if fk.model_sha256!=model.model_sha256:raise ValueError('FK/source model identity differs')
        geometry=param('/grasp_6d/remote/gripper_geometry',{})
        gripper=GripperGeometry(float(geometry.get('max_inner_gap_m',.05)),
            float(geometry.get('width_safety_margin_per_side_m',.002)),
            np.asarray(geometry.get('finger_box_xyz_m',[.0434,.0286,.06])),
            np.asarray(geometry.get('palm_box_xyz_m',[.1175,.155,.0774])),
            float(geometry.get('support_clearance_m',.003)))
        opening=2.*recorded['request']['right_finger_position_m']
        execution_path=provenance_path.parent.parent/'virtual_execution/configuration.json'
        limits=json.loads(execution_path.read_bytes())['speed_limits_rad_s']
        result.update(queries=reference(query_path),original_recorded_plan=reference(original_plan_path),
            original_native_provenance=reference(provenance_path),original_build=reference(build_path),
            original_parameters=reference(parameter_path),source_model=model_record,
            source_model_digest=model.digest,source_sample_fields=sample,
            recorded_controller=reference(controller_path),controller_binding=reference(binding_path),
            contact_plan=reference(contact_path),contact_plan_binding=reference(plan_binding_path),
            query_sources={str(k):dict(sequence=k,raw_line_sha256=sha(v[0])) for k,v in selected.items()},
            original_retiming_request=recorded['request'],original_native_seed=provenance['seed'],
            expected_nominal_sha256=expected,original_speed_limits=limits,
            execution_configuration=reference(execution_path),recorded_opening_m=opening,
            observed_wire_hold=dict(positions=list(wire_hold.positions),velocities=list(wire_hold.velocities),
                                    accelerations=list(wire_hold.accelerations)))
        stage='native_startup';budget()
        native=NativeMoveIt(build_path,parameter_path,output/'native',provenance['seed'])
        stage='recorded_nominal_control';budget();result['native_queries_attempted']+=1
        control_result=native.query(deepcopy(recorded['request']))
        nominal_control=trajectory(control_result,NS(rospy=rospy))
        result['nominal_control']=dict(result=control_result,trajectory=save_bytes('nominal_control.bin',nominal_control))
        if sha(wire(nominal_control))!=expected:
            raise ValueError('nominal native replay byte mismatch; conditional shifted query prohibited')
        result['nominal_control']['byte_exact_recorded_nominal']=True
        if not MoveItPlanner._same_joint_path_geometry(pre_nominal,nominal_control):
            raise ValueError('original nominal retiming changed path geometry')
        stage='pure_compensated_path';budget()
        shifted,evidence=compensate_cartesian_path(pre_nominal,fk,sample,
            contact.poses[binding['failure']['goal_index']],following_model=model)
        result['pure_compensation']=dict(evidence=evidence,
            trajectory=save_bytes('conditional_shifted_before_retime.bin',shifted),conditional_not_history=True)
        if max(abs(a-b) for a,b in zip(shifted.joint_trajectory.points[0].positions,wire_hold.positions))>1e-9:
            raise ValueError('shifted start does not match genuine recorded wire hold')
        request=deepcopy(recorded['request'])
        request['path']=[list(point.positions) for point in shifted.joint_trajectory.points]
        if any(request[key]!=recorded['request'][key] for key in request if key!='path'):
            raise ValueError('conditional retiming changed a field other than path')
        result['conditional_retiming_request']=request
        stage='conditional_shifted_retime';budget();result['native_queries_attempted']+=1
        conditional=native.query(request)
        retimed=trajectory(conditional,NS(rospy=rospy))
        result['conditional_shifted']=dict(native_result=conditional,
            trajectory=save_bytes('conditional_shifted_retimed.bin',retimed),conditional_not_history=True,
            first_point=point_fields(retimed.joint_trajectory.points[0]) if retimed.joint_trajectory.points else None,
            point_count=len(retimed.joint_trajectory.points))
        if not MoveItPlanner._same_joint_path_geometry(shifted,retimed):
            raise ValueError('conditional compensated retiming changed path geometry')
        stage='original_full_geometry_and_speed';budget()
        result['nominal_full_geometry']=outcome(validate_observation_trajectory,
            nominal_control,scene,fk,gripper,opening,physical_hold)
        result['conditional_shifted']['full_geometry']=outcome(validate_observation_trajectory,
            retimed,scene,fk,gripper,opening,wire_hold)
        result['conditional_shifted']['velocity_analysis']=outcome(
            analyze_observation_trajectory_velocity,retimed,wire_hold,limits)
        result['conditional_shifted']['strict_velocity']=outcome(
            validate_observation_trajectory_velocity,retimed,wire_hold,limits)
        result['component_computation_completed']=True
        result['all_replayed_checks_passed']=all(row['returned'] for row in [
            result['nominal_full_geometry'],result['conditional_shifted']['full_geometry'],
            result['conditional_shifted']['strict_velocity']])
        for label,row in [('nominal_full_geometry',result['nominal_full_geometry']),
                ('conditional_shifted_full_geometry',result['conditional_shifted']['full_geometry']),
                ('conditional_shifted_strict_velocity',result['conditional_shifted']['strict_velocity'])]:
            if not row['returned']:
                result['first_replayed_rejection']=dict(stage=label,**row)
                break
    except BaseException as error:
        result['component_computation_completed']=False
        result['all_replayed_checks_passed']=False
        result['first_failure']=dict(stage=stage,type=type(error).__name__,reason=str(error),
            traceback=''.join(traceback.format_exception(type(error),error,error.__traceback__)))
    finally:
        if native is not None:
            try:native.close()
            except BaseException as error:
                result['native_cleanup_failure']=dict(type=type(error).__name__,reason=str(error))
                result['all_replayed_checks_passed']=False
            result['actual_native_queries']=native.sequence
        for filename in ('provenance.json','queries.jsonl','process_result.json','startup_readiness.json'):
            path=output/'native'/filename
            if path.is_file():result.setdefault('new_native_provenance',{})[filename]=reference(path)
        result['wall_sec']=time.monotonic()-started
        write_new(output/'results.json',result)
    print(json.dumps(plain(dict(results=str(output/'results.json'),
        all_replayed_checks_passed=result['all_replayed_checks_passed'],
        first_failure=result.get('first_failure'),first_replayed_rejection=result.get('first_replayed_rejection'),
        native_queries=result.get('actual_native_queries',0))),allow_nan=False))
    return 0 if result['all_replayed_checks_passed'] else 2


if __name__=='__main__':raise SystemExit(main())
