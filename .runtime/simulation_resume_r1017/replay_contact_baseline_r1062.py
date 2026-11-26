"""Recorded R1050 contact-baseline component replay; no planner or motion.

Run only in the existing network-denied isolation, with an explicit output.
This replays original pure geometry/velocity kernels on authentic message
bytes. It does not recreate the unrecorded gateway provider's ownership or
completed-command snapshot, and grants no submission or world authority.
"""
import argparse
from copy import deepcopy
from dataclasses import fields,replace
import hashlib
import io
import json
import os
from pathlib import Path
import sys
import time
from types import SimpleNamespace as NS

WORKSPACE=Path(__file__).resolve().parents[2]
sys.path.insert(0,str(WORKSPACE))


def raw_sha(value):
    return hashlib.sha256(value).hexdigest()


def wire(message):
    stream=io.BytesIO();message.serialize(stream);return stream.getvalue()


def point_record(point):
    return dict(positions=list(point.positions),velocities=list(point.velocities),
        accelerations=list(point.accelerations),
        time_from_start_ns=point.time_from_start.to_nsec() if hasattr(point,'time_from_start') else None)


def call_record(function,*args,**kwargs):
    started=time.monotonic()
    try:
        value=function(*args,**kwargs)
        return dict(returned=True,value=value,wall_sec=time.monotonic()-started)
    except Exception as error:
        record=dict(returned=False,type=type(error).__name__,reason=str(error),
                    wall_sec=time.monotonic()-started)
        if hasattr(error,'audit'):record['audit']=error.audit
        return record


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--plan',type=Path,required=True,help='frozen R1060 criteria')
    parser.add_argument('--inputs',type=Path,required=True,help='R1061 original message extraction')
    parser.add_argument('--native-provenance',type=Path,required=True)
    parser.add_argument('--execution-configuration',type=Path)
    parser.add_argument('--output',type=Path,required=True)
    parser.add_argument('--sequence',type=int,default=8739)
    args=parser.parse_args()
    if os.environ.get('INTEGRATED_SANDBOX')!='1':
        raise RuntimeError('network-denied kernel isolation required')
    if os.environ.get('INTEGRATED_HOST_NET_NS')==os.readlink('/proc/self/ns/net'):
        raise RuntimeError('host network namespace is forbidden')
    from simulation_validation.evidence import checked_path,reference,write_new,plain
    from simulation_validation.native_commander import trajectory
    from simulation_validation.transport import parameter_tree
    import numpy as np
    import rospy
    from control_msgs.msg import JointTrajectoryControllerState
    from alicia_flexible_grasp_supervisor.msg import Grasp6DPlan
    from alicia_flexible_grasp.robot.observation_path_guard import (
        FrozenObservationScene,SerialUrdfFk,validate_observation_trajectory,
        analyze_observation_trajectory_velocity,validate_observation_trajectory_velocity,
        wire_digest)
    from alicia_flexible_grasp.grasp.gripper_geometry import GripperGeometry
    from alicia_flexible_grasp.robot.following_model import SourceBiasModel,validate_source_bias_model
    from alicia_flexible_grasp.robot.physical_reference_contract import physical_reference_from_wire

    criteria=json.loads(args.plan.read_bytes())
    query_path=checked_path(criteria['queries'])
    query_rows=[]
    with query_path.open('rb') as stream:
        for line in stream:
            item=json.loads(line)
            if item['sequence']==args.sequence:query_rows.append((line,item))
    if len(query_rows)!=1:raise ValueError('exactly one bound native retiming result required')
    query_raw,query=query_rows[0]
    if query['request']['operation']!='retime' or query['result'].get('solved') is not True:
        raise ValueError('recorded successful retiming result required')
    nominal=trajectory(query['result'],NS(rospy=rospy))
    raw_nominal=wire(nominal);digest=raw_sha(raw_nominal)
    if digest!=criteria['exact_retimed_trajectory_sha256']:
        raise ValueError('recorded nominal trajectory byte hash differs')

    binding_path=args.inputs/'controller_binding.json'
    binding=json.loads(binding_path.read_bytes())
    if (binding['input_refs']['round_00/results.json']['sha256']!=criteria['world']['sha256']
            or binding['input_refs']['production_graph/results.json']['sha256']!=criteria['publications']['sha256']):
        raise ValueError('extracted controller/failure source differs from frozen comparison')
    state_path=args.inputs/'controller_state.bin';state_raw=state_path.read_bytes()
    if raw_sha(state_raw)!=binding['wire_sha256']:raise ValueError('controller bytes differ')
    state=JointTrajectoryControllerState();state.deserialize(state_raw)
    failure=binding['failure'];model_record=failure['physical_reference_episode']['model']
    if failure['trajectory_sha256']!=digest:raise ValueError('failure belongs to another trajectory')
    model_kwargs={f.name:model_record[f.name] for f in fields(SourceBiasModel)}
    for key in ('joint_names','source_sdk_positions_rad','source_accepted_positions_rad',
                'bias_rad','source_bias_limit_rad'):
        model_kwargs[key]=tuple(model_kwargs[key])
    model=validate_source_bias_model(SourceBiasModel(**model_kwargs))
    names=tuple(nominal.joint_trajectory.joint_names)
    if (tuple(state.joint_names)!=names or names!=model.joint_names
            or binding['epoch_ns']!=model.epoch_ns
            or state.header.stamp.to_nsec()!=binding['header_stamp_ns']):
        raise ValueError('controller names, source clock or epoch differs')
    wire_hold=deepcopy(state.desired)
    if max(abs(a-b) for a,b in zip(wire_hold.positions,model.source_sdk_positions_rad))>1e-12:
        raise ValueError('authentic observed wire hold does not match the source model')
    physical_hold=physical_reference_from_wire(wire_hold,model,names)
    first=nominal.joint_trajectory.points[0]
    start_error=max(abs(a-b) for a,b in zip(first.positions,model.source_accepted_positions_rad))
    mapped_error=max(abs(a-b) for a,b in zip(physical_hold.positions,first.positions))
    if max(start_error,mapped_error)>1e-12:
        raise ValueError('nominal accepted start and mapped observed baseline differ')

    provenance=json.loads(args.native_provenance.read_bytes())
    parameter_path=checked_path(provenance['parameters'])
    parameters=json.loads(parameter_path.read_bytes())['parameters']
    tree=parameter_tree(parameters)
    def param(name,default=None):
        value=tree
        try:
            for part in name.strip('/').split('/'):value=value[part]
            return deepcopy(value)
        except (KeyError,TypeError):return default
    maximum_age=float(param('/robot/strict_execution_controller_sync_max_feedback_age_sec',.5))
    observed_age_ns=binding['failure_source_ns']-state.header.stamp.to_nsec()
    if not 0<=observed_age_ns<=round(maximum_age*1e9):
        raise ValueError('recorded observed controller state is stale or future')
    # This is only a recorded-input precondition. The real provider's internal
    # completed-command provenance was not serialized and is not manufactured.

    plan_path=args.inputs/'contact_plan.bin';plan_raw=plan_path.read_bytes()
    plan_binding_path=args.inputs/'contact_plan_binding.json'
    plan_binding=json.loads(plan_binding_path.read_bytes())
    if raw_sha(plan_raw)!=plan_binding['wire_sha256']:raise ValueError('contact plan bytes differ')
    contact=Grasp6DPlan();contact.deserialize(plan_raw)
    if contact.plan_id!=failure['plan_id'] or contact.plan_id!=plan_binding['plan_id_expected']:
        raise ValueError('contact scene plan identity differs')
    if wire(contact)!=plan_raw:raise ValueError('contact plan did not round trip byte-for-byte')
    scene=FrozenObservationScene.from_contact_plan(contact)
    xml=param('/robot_description');fk=SerialUrdfFk(xml,names)
    if fk.model_sha256!=model.model_sha256:raise ValueError('original model identity differs')
    geometry=param('/grasp_6d/remote/gripper_geometry',{})
    gripper=GripperGeometry(float(geometry.get('max_inner_gap_m',.05)),
        float(geometry.get('width_safety_margin_per_side_m',.002)),
        np.asarray(geometry.get('finger_box_xyz_m',[.0434,.0286,.06])),
        np.asarray(geometry.get('palm_box_xyz_m',[.1175,.155,.0774])),
        float(geometry.get('support_clearance_m',.003)))
    # NativeCommander.query's recorded conversion is gap/2; no new observation.
    opening=2.*query['request']['right_finger_position_m']
    def geometry_call(reference,curve=nominal,frozen_scene=scene):
        return validate_observation_trajectory(curve,frozen_scene,fk,gripper,opening,reference)
    original=call_record(geometry_call,first)
    corrected=call_record(geometry_call,physical_hold)
    # Component negatives keep the unchanged original stationary predicate.
    negatives={}
    for field in ('velocities','accelerations'):
        moving=NS(positions=list(physical_hold.positions),velocities=list(physical_hold.velocities),
                  accelerations=list(physical_hold.accelerations))
        getattr(moving,field)[0]=.001
        negatives['actual_hold_nonzero_'+field]=call_record(geometry_call,moving)
    # A separately labelled counterfactual support plane intersects the same
    # unchanged path. Its identity is different; it is never presented as the
    # recorded scene, an admissible rich plan, or a physical collision trial.
    obstructed=replace(scene,offset=scene.offset-1.,
        digest=raw_sha((scene.digest+'constructed_support_plane_one_metre_higher').encode()))
    negatives['constructed_support_plane_collision']=call_record(
        geometry_call,physical_hold,frozen_scene=obstructed)

    # Original per-axis contact command limits remain explicit. The returned
    # scaling advice is not execution permission or a change to trajectory time.
    execution_path=(args.execution_configuration or
                    args.native_provenance.parent.parent/'virtual_execution/configuration.json')
    execution_config=json.loads(execution_path.read_bytes())
    limits=execution_config['speed_limits_rad_s']
    velocity=call_record(analyze_observation_trajectory_velocity,nominal,physical_hold,limits)
    strict_velocity=call_record(validate_observation_trajectory_velocity,nominal,physical_hold,limits)
    low_limits={name:1e-12 for name in names}
    negatives['constructed_real_speed_violation']=call_record(
        validate_observation_trajectory_velocity,nominal,physical_hold,low_limits)
    for record in negatives.values():record['constructed_not_observed']=True

    # Explicit constructed arithmetic controls, not new measurements. Their
    # different starts and biases prevent a scene-specific coordinate offset
    # from being mistaken for a reusable mapping contract.
    mapping_controls=[]
    quantum=2.*np.pi/4096.
    for index,(counts,bias) in enumerate([
            ((3,-2,1,0,2,-1),(.01,-.02,.005,0.,.003,-.004)),
            ((-4,1,0,2,-1,3),(-.015,.01,-.01,.005,0.,.002))]):
        sdk=tuple(value+count*quantum for value,count in zip(model.source_sdk_positions_rad,counts))
        accepted=tuple(value-offset for value,offset in zip(sdk,bias))
        changed=validate_source_bias_model(replace(model,binding_id=model.binding_id+'-constructed-'+str(index),
            source_sdk_positions_rad=sdk,source_accepted_positions_rad=accepted,bias_rad=bias))
        constructed=NS(positions=sdk,velocities=(0.,)*6,accelerations=(0.,)*6)
        mapped=physical_reference_from_wire(constructed,changed,names)
        error=max(abs(a-b) for a,b in zip(mapped.positions,accepted))
        if error>1e-12:raise ValueError('constructed generic mapping changed its physical start')
        mapping_controls.append(dict(constructed_not_observed=True,source_sdk_positions_rad=sdk,
            source_accepted_positions_rad=accepted,bias_rad=bias,mapped_positions_rad=mapped.positions,
            maximum_error_rad=error,execution_authorized=False))

    if wire_digest(nominal)!=digest:raise ValueError('component replay changed trajectory bytes')
    args.output.mkdir(parents=True,exist_ok=True)
    target=args.output/'nominal_trajectory.bin'
    with target.open('xb') as stream:stream.write(raw_nominal)
    if target.read_bytes()!=raw_nominal:raise OSError('nominal byte readback differs')
    result=dict(schema=1,kind='recorded_contact_controller_baseline_component',
        plan=reference(args.plan),input_binding=reference(binding_path),
        controller_state=reference(state_path),contact_plan=reference(plan_path),
        contact_plan_binding=reference(plan_binding_path),native_provenance=reference(args.native_provenance),
        original_parameters=reference(parameter_path),queries=reference(query_path),
        execution_configuration=reference(execution_path),
        query_sequence=args.sequence,query_raw_line_sha256=raw_sha(query_raw),
        trajectory=reference(target),trajectory_sha256=digest,point_count=len(nominal.joint_trajectory.points),
        first_planned_point=point_record(first),observed_wire_hold=point_record(wire_hold),
        physical_hold=dict(positions=list(physical_hold.positions),velocities=list(physical_hold.velocities),
                           accelerations=list(physical_hold.accelerations)),
        source_model=model_record,source_model_digest=model.digest,
        first_point_minus_accepted_max_rad=start_error,mapped_hold_minus_first_point_max_rad=mapped_error,
        recorded_controller_age_ns=observed_age_ns,original_freshness_limit_sec=maximum_age,
        opening_m=opening,opening_source='unchanged native request per-finger displacement times two',
        original_planned_point_baseline=original,correct_observed_physical_baseline=corrected,
        original_velocity_analysis=velocity,original_strict_velocity=strict_velocity,
        unchanged_source_speed_limits=limits,negative_controls=negatives,
        constructed_generic_mapping_controls=mapping_controls,
        collision_negative_scope='constructed intersecting support plane only; original positive scene unchanged',
        original_provider_stale_or_unmatched_ownership_negatives='not_recreated; internal snapshot unavailable',
        original_current_reference_provider_invoked=False,
        original_gateway_completed_command_reference_snapshot='not_retained',
        provider_ownership_and_live_authority_recreated=False,
        corrected_geometry_is_replay_component_only=True,
        compensated_retiming_and_geometry='not_reached_in_original; not_recreated_here',
        hardware_connected=False,network_requests=0,physical_steps=0,execution_authorized=False,
        simulation_phase_success=False,lift_tested=False)
    write_new(args.output/'results.json',result)
    print(json.dumps(plain(dict(trajectory_sha256=digest,
        original_rejection=original.get('reason'),
        corrected_geometry_returned=corrected['returned'],
        corrected_geometry_reason=corrected.get('reason'),
        results=str(args.output/'results.json'))),allow_nan=False))
    return 0 if (not original['returned'] and original.get('reason')==failure['reason']) else 2


if __name__=='__main__':raise SystemExit(main())
