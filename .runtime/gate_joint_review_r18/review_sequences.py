"""Independent replay of constructed r3 curves and newly frozen contact evidence."""
import argparse
from copy import deepcopy
from dataclasses import asdict
import gzip
import hashlib
import json
import os
from pathlib import Path
import subprocess
import sys
import time
from types import SimpleNamespace
import numpy as np


def main():
    p=argparse.ArgumentParser();p.add_argument('--workspace',required=True);p.add_argument('--handoff',required=True);p.add_argument('--codec',required=True);p.add_argument('--output',required=True)
    a=p.parse_args();W=Path(a.workspace);H=Path(a.handoff);out=Path(a.output);assert not out.exists()
    sys.path.insert(0,str(W/'src/alicia_flexible_grasp_supervisor/src'))
    import rospy
    from geometry_msgs.msg import Pose
    from moveit_msgs.msg import RobotTrajectory
    from trajectory_msgs.msg import JointTrajectoryPoint
    from alicia_flexible_grasp.robot.observation_path_guard import SerialUrdfFk,FrozenObservationScene,validate_observation_trajectory,wire_digest
    from alicia_flexible_grasp.robot.pregrasp_compensation import pose_matrix
    from alicia_flexible_grasp.grasp import gripper_geometry as g
    from alicia_flexible_grasp.grasp.contact_height_margin import evaluate_contact_height_margin
    from alicia_flexible_grasp.grasp.contact_evidence import encode_contact_evidence,decode_contact_evidence
    from alicia_flexible_grasp.vision.multiview_surface import FusedTargetSurface
    from alicia_flexible_grasp.vision.target_observation import TargetTrackIdentity
    sha=lambda p:hashlib.sha256(p.read_bytes()).hexdigest()
    r3=H/'sequence_feasibility_r3/result.json';assert sha(r3)=='19dcf6683d6db1974909441406b5dcd9189c92592d48a54e1320716dc17edb80'
    r2=H/'endpoint_feasibility_r2/result.json';assert sha(r2)=='73d35d37c028e648237b77b20bf1e2bf616948b8fe39a22c69610126ea7e050b'
    old=json.loads(r3.read_text());witnesses={r['index']:r for r in json.loads(r2.read_text())};rows=[];start=time.monotonic();cpu=time.process_time()
    for item in old:
        witness=witnesses[item['index']];raw=gzip.decompress(Path(witness['input_receipt']).read_bytes());assert hashlib.sha256(raw).hexdigest()==witness['input_sha256'];d=json.loads(raw)
        for filename,expected in d['config']['replay_source_sha256'].items():
            files=list((W/'src/alicia_flexible_grasp_supervisor/src/alicia_flexible_grasp').rglob(filename));assert len(files)==1 and sha(files[0])==expected
        scene=FrozenObservationScene(**{k:np.array(v) if k in ['center','normal','rotation','size'] else v for k,v in d['scene'].items()})
        fk=SerialUrdfFk(d['model']['xml'],d['checked_curve']['joint_names']);gr=g.GripperGeometry(**d['config']['evaluated_gripper'])
        bias=np.array(d['following_sample']['sdk_positions_rad'])-d['following_sample']['accepted_positions_rad']
        raw=gzip.decompress(Path(witness['surface_source']).read_bytes());assert hashlib.sha256(raw).hexdigest()==witness['surface_raw_sha256'];s=json.loads(raw)
        surface=FusedTargetSurface(TargetTrackIdentity(**s['identity']),np.array(s['points_base']),np.array(s['view_indices']),tuple(s['view_stamps_ns']),s['view_sources'])
        delta=np.array(item['delta_base_m']);values=deepcopy(d['plan_data']['poses_xyz_xyzw']);poses=[]
        for value in values:
            value[:3]=(np.array(value[:3])+delta).tolist();pose=Pose();pose.position.x,pose.position.y,pose.position.z=value[:3];pose.orientation.x,pose.orientation.y,pose.orientation.z,pose.orientation.w=value[3:];poses.append(pose)
        transforms=[pose_matrix(v) for v in values];old_e=json.loads(d['plan_data']['contact_geometry_evidence']);goal=transforms[2]
        bilateral,bounds=g.evaluate_bilateral_surface_evidence_and_bounds(surface,old_e['contact_center_base'],goal[:3,1],goal[:3,2],gr,support_normal_base=s['reference']['support_normal_base'])
        fit=old_e['opening_fit_clearance_each_side_m'];required=bilateral.measured_width_m+2.*fit
        gate=g.evaluate_explicit_candidate(robot_description=d['model']['xml'],gripper=gr,candidate_center_base=old_e['contact_center_base'],candidate_tool0_base=goal[:3,3],R_base_tool=goal[:3,:3],required_open_width_m=required,target_points_base=surface.points_base,obb_center_base=scene.center,R_base_obb=scene.rotation,obb_size_xyz_m=scene.size,support_normal_base=scene.normal,support_offset_m=scene.offset,pregrasp_T_base_tool=transforms[0],approach_T_base_tool=transforms[1],grasp_T_base_tool=goal,lift_T_base_tool=transforms[3],opening_fit_clearance_each_side_m=fit,contact_height_bounds_m=bounds,bilateral_surface_evidence=bilateral,contact_height_axis_base_override=goal[:3,2],minimum_contact_patch_overlap_m=old_e['minimum_contact_overlap_m'])
        assert gate.ok
        encoded=encode_contact_evidence(contact_center_base=old_e['contact_center_base'],contact_height_axis_base=goal[:3,2],contact_height_bounds_m=bounds,minimum_contact_overlap_m=old_e['minimum_contact_overlap_m'],grasp_pose=poses[2],measured_contact_width_m=bilateral.measured_width_m,opening_fit_clearance_each_side_m=fit,required_open_width_m=gate.required_open_width_m)
        plan=SimpleNamespace(contact_geometry_evidence=encoded,poses=poses,required_open_width_m=gate.required_open_width_m,model_choice='unknown_tabletop',diagnostic='CONTACT_EXECUTION_PLAN')
        fresh=decode_contact_evidence(plan,required=True)
        assert fresh['contact_center_base']==old_e['contact_center_base']
        np.testing.assert_array_equal(fresh['contact_height_bounds_m'],old_e['contact_height_bounds_m'])
        def height(actual):
            return evaluate_contact_height_margin(translation_evidence_limit_m=d['config']['grasp']['handeye_translation_max_error_m'],gripper=gr,planned_T_base_tool0=goal,actual_T_base_tool0=actual,
                contact_center_base=fresh['contact_center_base'],contact_height_axis_base=fresh['contact_height_axis_base'],contact_height_bounds_m=fresh['contact_height_bounds_m'],minimum_contact_overlap_m=fresh['minimum_contact_overlap_m'],support_normal_base=scene.normal,support_offset_m=scene.offset,opening_width_m=d['opening_m'])
        row=dict(index=item['index'],receipt_sha256=witness['input_sha256'],fresh_contact_evidence=encoded,fresh_contact_evidence_sha256=hashlib.sha256(encoded.encode()).hexdigest(),explicit_gate=asdict(gate),fresh_height_planned=height(goal),curves={})
        curves={}
        for name,data in item['curve_data'].items():
            curve=RobotTrajectory();curve.joint_trajectory.joint_names=d['checked_curve']['joint_names']
            for q,t in zip(data['positions_rad'],data['times_sec']):
                curve.joint_trajectory.points.append(JointTrajectoryPoint(positions=q,velocities=[0.]*6,accelerations=[0.]*6,time_from_start=rospy.Duration.from_sec(t)))
            assert wire_digest(curve)==data['sha256'];curves[name]=curve
        for first,second in [('observation_to_pregrasp_command','pregrasp_correction_command'),('pregrasp_correction_command','approach_command'),('approach_command','grasp_predicted_command'),('observation_to_pregrasp_predicted_actual','pregrasp_correction_predicted_actual'),('pregrasp_correction_predicted_actual','approach_predicted_actual'),('approach_predicted_actual','grasp_nominal')]:
            np.testing.assert_allclose(curves[first].joint_trajectory.points[-1].positions,curves[second].joint_trajectory.points[0].positions,rtol=0,atol=1e-12)
        command=np.array([p.positions for p in curves['grasp_predicted_command'].joint_trajectory.points])
        quantized=np.array([p.positions for p in curves['grasp_quantized_command_waypoint_diagnostic'].joint_trajectory.points])
        run=subprocess.run([a.codec],input='\n'.join(format(float(v),'.17g') for v in command.flat)+'\n',text=True,capture_output=True,check=True)
        codec=np.array([float(line.split()[1]) for line in run.stdout.splitlines()]).reshape(command.shape)
        quantization_difference=float(np.max(np.abs(codec-quantized)));assert quantization_difference<2e-15
        row['max_waypoint_driver_codec_difference_rad']=quantization_difference;row['all_stage_boundary_holds_continuous']=True
        row['fresh_height_quantized_conditional_actual']=height(fk(codec[-1]-bias))
        assert row['fresh_height_planned']['ok'] and row['fresh_height_quantized_conditional_actual']['ok']
        for name,curve in curves.items():
            begin=time.monotonic();proof=validate_observation_trajectory(curve,scene,fk,gr,d['opening_m'],deepcopy(curve.joint_trajectory.points[0]),max_seconds=10.,max_checks=8192)
            row['curves'][name]=dict(wire_sha256=wire_digest(curve),geometry_passed=True,proof=proof,actual_elapsed_s=time.monotonic()-begin)
            print('PASS',item['index'],name,flush=True)
        rows.append(row)
    result=dict(schema=1,diagnostic_only=True,execution_authorized=False,physical_grasp_success=False,
        source_result_sha256=sha(r3),source_script_sha256=sha(H/'sequence_feasibility_r3/diagnose.py'),rows=rows,
        all_20_constructed_curve_wire_hashes_restored=True,original_complete_moveit_paths_replayed=False,actual_hardware_timing_reproduced=False,whole_arm_moveit_checked=False,
        full_registered_wrapper_and_lifecycle_executed=False,production_pure_explicit_gate_and_contact_encode_decode_checked=True,
        limitations=['Constructed curves use diagnostic timing and zero waypoint derivatives.', 'Quantized waypoint splines do not replay actual serial timing or prove future bias.', 'Production must acquire fresh inputs and run exact committed full curves and whole-arm checks.'],
        script_sha256=sha(Path(__file__)),resource=dict(cpu_affinity=sorted(os.sched_getaffinity(0)),elapsed_s=time.monotonic()-start,cpu_s=time.process_time()-cpu))
    out.write_text(json.dumps(result,sort_keys=True,indent=2,allow_nan=False)+'\n');print('OUTPUT_SHA256',sha(out),flush=True)


if __name__=='__main__':main()
