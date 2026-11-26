"""Original contact compensation/guards on an actual MuJoCo endpoint.

This is a bounded, read-only planning component. It neither enters the task
gateway nor replaces its clock, ownership, following or dynamic-twin checks.
"""
import argparse
from copy import deepcopy
import json
import os
from pathlib import Path
import time
from types import SimpleNamespace

from .evidence import reference,write_new
from .trajectory_component import ARM,hold_point,wire,SourceSpline,checked


def probe(args,output):
    import rospy
    from sensor_msgs.msg import JointState
    from alicia_flexible_grasp_supervisor.srv import CheckContactSequenceRequest,CheckContactSequenceResponse
    from alicia_flexible_grasp.robot.observation_path_guard import (
        SerialUrdfFk,FrozenObservationScene,wire_digest,analyze_observation_trajectory_velocity,
        validate_observation_trajectory,ObservationPathError)
    from alicia_flexible_grasp.robot.contact_sequence_precheck import contact_precheck_gripper
    from alicia_flexible_grasp.robot.contact_linear_compensation import (
        compensate_cartesian_path,ContactLinearCompensationGateway)
    from alicia_flexible_grasp.robot.moveit_planner import MoveItPlanner
    from .native_commander import NativeCommander,trajectory
    from .inprocess_transport import InProcessTransport
    baseline=json.loads(args.baseline.read_bytes())
    if not baseline.get('trajectory_component',{}).get('passed') or baseline['termination']!='completed':
        raise ValueError('completed measured pregrasp component required')
    config=json.loads(checked(baseline['configuration']).read_bytes())
    snapshot_path=args.baseline.parent.parent/'latest.json'
    snapshot=json.loads(snapshot_path.read_bytes())
    if snapshot['run_id']!=baseline['run_id'] or snapshot['mode']!='finished_mj_step':
        raise ValueError('actual endpoint snapshot identity mismatch')
    source_ns=snapshot['producer_utc_ns']
    preparation_ref=config.get('trajectory_component')
    if preparation_ref is None:
        stage_config=json.loads(checked(config['motion_stage']).read_bytes())
        preparation_ref=stage_config['original_pregrasp_preparation']
    prepared=json.loads(checked(preparation_ref).read_bytes())
    request=CheckContactSequenceRequest().deserialize(checked(prepared['source_request']).read_bytes())
    response=CheckContactSequenceResponse().deserialize(checked(prepared['source_response']).read_bytes())
    evidence=json.loads(response.evidence_json)
    if not response.success or evidence['plan_id']!=request.plan.plan_id:
        raise ValueError('precheck source identity invalid')
    parameter_path=checked(prepared['configuration']);params=json.loads(parameter_path.read_bytes())['parameters']
    wanted=evidence['contact_prediction']['nominal_trajectory_sha256']
    original=[]
    for line in checked(prepared['source_queries']).open():
        row=json.loads(line)
        if row.get('request',{}).get('operation')!='cartesian' or not row.get('result',{}).get('points'):
            continue
        tr=trajectory(row['result'],SimpleNamespace(rospy=rospy))
        if wire_digest(tr)==wanted:original.append(row)
    if len(original)!=1:raise ValueError('unique source nominal contact query required')
    measured=baseline['observed']['last'];sdk=measured['ctrl'][:6];actual=measured['joint_qpos'][:6]
    gap=measured['joint_qpos'][7]-measured['joint_qpos'][6]
    fk=SerialUrdfFk(params['/robot_description'],ARM)
    scene=FrozenObservationScene.from_contact_plan(request.plan)
    geometry={key.rsplit('/',1)[1]:value for key,value in params.items() if key.startswith('/grasp_6d/remote/gripper_geometry/')}
    gripper=contact_precheck_gripper(geometry)
    if not 0.<gap<=gripper.max_inner_gap_m:raise ValueError('measured gap outside physical cap')
    query=deepcopy(original[0]['request']);query.update(start=actual,right_finger_position_m=gap/2.)
    result=dict(schema=1,kind='actual_endpoint_contact_planning_component',baseline=reference(args.baseline),
        source_preparation=reference(checked(preparation_ref)),source_parameters=reference(parameter_path),
        native_build=reference(args.native_build),original_query_sequence=original[0]['sequence'],
        original_query=original[0]['request'],actual_feedback_query=query,
        changed_query_fields=['start','right_finger_position_m'],
        source_plan_stamp_ns=int(request.plan.header.stamp.to_nsec()),
        endpoint_snapshot=reference(snapshot_path),endpoint_source_utc_ns=source_ns,
        endpoint_source_monotonic_ns=snapshot['producer_monotonic_ns'],
        endpoint_simulation_time_sec=snapshot['simulation_time_sec'],
        baseline_ended_utc_ns=baseline['ended_utc_ns'],measured_gap_m=gap,
        measured_cad_aperture_m=measured['aperture_m'],stages=[],physical_steps=0,
        execution_authorized=False,full_task_trials=0,grasp_success=None,hardware_connected=False,
        source=reference(Path(__file__)))
    write_new(output/'configuration_criteria.json',dict(**result,
        criteria='unchanged source Cartesian interpolation, compensation, continuous geometry/velocity and FCL checks',
        model_or_limits_modified=False,object_truth_passed=False,maximum_wall_sec=45.))
    bus=InProcessTransport(params,source_ns).install();native=None
    stage='native_cartesian';began=time.monotonic();deadline=began+45.
    def remaining():
        left=deadline-time.monotonic()
        if left<=0:raise TimeoutError('bounded contact planning deadline')
        return left
    try:
        native=NativeCommander(bus,args.native_build,parameter_path,output/'native_moveit',20261105)
        feedback=JointState();feedback.name=list(ARM)+['right_finger'];feedback.position=list(actual)+[gap]
        feedback.velocity=list(measured['joint_qvel'][:6])+[measured['joint_qvel'][7]-measured['joint_qvel'][6]]
        feedback.header.stamp=rospy.Time(source_ns//1000000000,source_ns%1000000000)
        native.on_feedback(feedback)
        solved=native.native.query(query,timeout=min(8.,remaining()))
        result['native_cartesian']={k:v for k,v in solved.items() if k!='points'}
        if not solved.get('solved') or solved.get('fraction')!=1.:
            result.update(status='rejected',first_failure_stage=stage,failure='INCOMPLETE_NATIVE_CARTESIAN_PATH')
            return result
        nominal=trajectory(solved,bus)
        result['stages'].append(dict(stage=stage,passed=True))
        stage='source_contact_compensation'
        sample=dict(model_sha256=fk.model_sha256,joint_names=list(ARM),sdk_positions_rad=sdk,accepted_positions_rad=actual)
        command,derivation=compensate_cartesian_path(nominal,fk,sample,request.plan.poses[2])
        result['compensation']=derivation;result['stages'].append(dict(stage=stage,passed=True))
        limits=prepared['joint_velocity_limits_rad_s'];timed={}
        for name,curve in (('nominal',nominal),('command',command)):
            stage=name+'_velocity'
            hold=hold_point(curve.joint_trajectory.points[0].positions)
            advice=analyze_observation_trajectory_velocity(curve,hold,limits)
            scaled,error=MoveItPlanner._stretch_trajectory_timing(curve,advice['required_time_scale']*(1.+1e-6))
            if error:raise ValueError(error)
            spline=SourceSpline(scaled,hold,limits)
            path=output/(name+'_retimed.bin');path.write_bytes(wire(scaled))
            result[name]=dict(trajectory=reference(path),duration_sec=spline.duration,
                velocity=spline.velocity_audit,timing_scale=advice['required_time_scale']*(1.+1e-6))
            result['stages'].append(dict(stage=stage,passed=True))
            timed[name]=scaled
            stage=name+'_continuous_geometry'
            result[name]['geometry']=validate_observation_trajectory(scaled,scene,fk,gripper,gap,hold,max_seconds=min(10.,remaining()))
            result['stages'].append(dict(stage=stage,passed=True))
            stage=name+'_native_fcl'
            holder=SimpleNamespace(manipulator_group='alicia')
            result[name]['native_fcl_checks']=ContactLinearCompensationGateway._contact_command_collision_check(
                holder,scaled,native.get_current_state(),deadline_check=remaining,controller_hold=hold)
            result['stages'].append(dict(stage=stage,passed=True))
        result.update(status='qualified_planning_component',first_failure_stage=None,
            measured_joint_positions_rad=list(actual),desired_hold_rad=list(sdk))
        return result
    except ObservationPathError as exc:
        result.update(status='rejected',first_failure_stage=stage,failure=str(exc),
            replay_sample=getattr(exc,'contact_replay_sample',None))
        return result
    finally:
        if native:native.close()
        bus.close();result['wall_sec']=time.monotonic()-began


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--baseline',type=Path,required=True)
    parser.add_argument('--native-build',type=Path,required=True)
    args=parser.parse_args()
    if os.environ.get('INTEGRATED_SANDBOX')!='1':raise RuntimeError('kernel isolation required')
    output=Path(os.environ['SIMULATION_VALIDATION_OUTPUT'])
    try:
        result=probe(args,output);write_new(output/'results.json',result)
        print(json.dumps({k:result.get(k) for k in ('status','first_failure_stage','failure','stages','wall_sec')},ensure_ascii=False))
    except BaseException as exc:
        write_new(output/'failure.json',dict(type=type(exc).__name__,message=str(exc),physical_steps=0,hardware_connected=False))
        raise


if __name__=='__main__':main()
