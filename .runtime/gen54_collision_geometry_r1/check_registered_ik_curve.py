#!/usr/bin/python3
"""Counterfactual offline IK and unchanged continuous Link6/7/8 proof.

This does not invoke MoveIt, a hardware gateway, or fabricate future feedback.
The locally solved curves and virtual stationary holds are diagnostic only.
"""
from pathlib import Path
import ast,gzip,hashlib,json,math,os,platform,struct,sys,time
from copy import deepcopy
OUT=Path('/media/zhuyupei/SanStand/实验记录/Robot-Controller/ros_log/full_latest_gen41_restart_20261018T011222Z/verification/gen54_collision_geometry_r1')
W=Path('/home/zhuyupei/alicia_wa_full/.worktrees/protocol-v3-upgrade')
C=W/'.runtime/gen54_integrated_candidate'
ALL_EXISTING=len(sys.argv)>1 and sys.argv[1]=='all_existing'
assert os.path.ismount('/media/zhuyupei/SanStand')
sys.dont_write_bytecode=True
uname=os.uname();platform.uname=lambda:platform.uname_result(*(tuple(uname)+(uname.machine,)))
platform.architecture=lambda *args,**kwargs:(str(8*struct.calcsize('P'))+'bit','ELF')
attempts=[]
def audit_guard(event,args):
    denied=event.startswith(('socket.','subprocess.'))or event in ('os.system','os.exec','os.posix_spawn','os.fork','pty.spawn')
    if event=='open' and args and isinstance(args[0],(str,bytes,os.PathLike)):
        flags=args[2]if len(args)>2 and isinstance(args[2],int)else 0
        mode=args[1]if len(args)>1 and isinstance(args[1],str)else ''
        if flags&(os.O_WRONLY|os.O_RDWR|os.O_CREAT|os.O_TRUNC|os.O_APPEND)or any(c in mode for c in 'wax+'):
            p=Path(os.fsdecode(args[0])).resolve();denied=OUT!=p and OUT not in p.parents
    if denied:
        attempts.append(dict(event=event,detail=repr(args)[:500]));raise RuntimeError('offline guard denied '+event)
sys.addaudithook(audit_guard)
sys.path[:0]=[str(C/'src/alicia_flexible_grasp_supervisor/src'),'/opt/ros/noetic/lib/python3/dist-packages']
import numpy as np
from tf.transformations import quaternion_matrix,quaternion_from_matrix
from moveit_msgs.msg import RobotTrajectory
from trajectory_msgs.msg import JointTrajectoryPoint
from geometry_msgs.msg import Pose
from genpy import Duration
from alicia_flexible_grasp.robot import observation_path_guard as guard
from alicia_flexible_grasp.grasp.gripper_geometry import GripperGeometry
from alicia_flexible_grasp.grasp.rich_plan_integrity import pose_values

def sha(raw):return hashlib.sha256(raw).hexdigest()
def serial(x):
    if isinstance(x,np.ndarray):return x.tolist()
    if isinstance(x,np.generic):return x.item()
    raise TypeError(type(x).__name__)
def extract(path,name,env):
    node=next(n for n in ast.parse(path.read_text()).body if isinstance(n,ast.FunctionDef)and n.name==name)
    exec(compile(ast.Module(body=[node],type_ignores=[]),str(path),'exec'),env)
    return env[name]

def rotlog(R):
    T=np.eye(4);T[:3,:3]=R;quat=quaternion_from_matrix(T)
    if quat[3]<0:quat=-quat
    n=np.linalg.norm(quat[:3])
    return 2*quat[:3]if n<1e-9 else quat[:3]*(2*math.atan2(n,quat[3])/n)
def error(T,goal):return np.r_[goal[:3,3]-T[:3,3],rotlog(goal[:3,:3]@T[:3,:3].T)]
def jacobian(fk,q):
    T=np.eye(4);axes=[]
    for origin,index,axis in fk.chain:
        T=T@origin
        if index is not None:
            axes.append((index,T[:3,3].copy(),T[:3,:3]@axis))
            T[:3,:3]=T[:3,:3]@guard._axis_rotation(axis,q[index])
    J=np.zeros((6,len(q)))
    for i,p,a in axes:J[:3,i]=np.cross(a,T[:3,3]-p);J[3:,i]=a
    return T,J
def solve(fk,goal,seed):
    q=np.array(seed,float);scale=np.array([1.,1.,1.,.15,.15,.15])
    for k in range(100):
        T,J=jacobian(fk,q);e=error(T,goal)
        if np.linalg.norm(e[:3])<1e-10 and np.linalg.norm(e[3:])<1e-9:
            return q,dict(ok=True,iterations=k,position_error_m=np.linalg.norm(e[:3]),orientation_error_rad=np.linalg.norm(e[3:]))
        Je=J*scale[:,None];ee=e*scale
        step=Je.T@np.linalg.solve(Je@Je.T+1e-12*np.eye(6),ee)
        step/=max(1.,np.max(np.abs(step))/.2)
        old=np.linalg.norm(ee);improved=False
        for factor in [1.,.5,.25,.125,.0625,.03125,.015625,.0078125]:
            trial=q+factor*step
            if np.any(trial<fk.limits[:,0])or np.any(trial>fk.limits[:,1]):continue
            if np.linalg.norm(error(fk(trial),goal)*scale)<old:
                q=trial;improved=True;break
        if not improved:break
    return q,dict(ok=False,iterations=k,position_error_m=np.linalg.norm(e[:3]),orientation_error_rad=np.linalg.norm(e[3:]))

def main():
    start=time.perf_counter();cpu=time.process_time();V=OUT.parent
    review=json.loads((V/'gen53_actual_handoff_monitor_r1/final_review_r1.json').read_bytes())
    ref=review['strict_completed_deliveries'][0]['immutable_replay_reference']
    blob=(Path(ref['store_root'])/ref['relative_path']).read_bytes();raw=gzip.decompress(blob)
    assert sha(blob)==ref['gzip_sha256']and sha(raw)==ref['object_sha256'];case=json.loads(raw)
    p=OUT/'registered_materialized_geometry.json';upstream=p.read_bytes()
    assert sha(upstream)=='316f72fa29e553506287595f3b9ae17eb86979ebb19867931582202509418c6e'
    materialized=json.loads(upstream)
    fk=guard.SerialUrdfFk(case['model']['xml'],case['checked_curve']['joint_names'])
    assert fk.model_sha256==case['model']['sha256']
    scene=guard.FrozenObservationScene(**{k:np.array(v)if k in ('center','normal','rotation','size')else v for k,v in case['scene'].items()})
    g=GripperGeometry(**{k:np.array(v)if isinstance(v,list)else v for k,v in case['config']['evaluated_gripper'].items()})
    robot=Path(guard.__file__).parent
    env=dict(guard.__dict__,deepcopy=deepcopy,pose_values=pose_values,ARM_NAMES=tuple(fk.names),quaternion_matrix=quaternion_matrix)
    extract(robot/'pregrasp_compensation.py','pose_matrix',env)
    compensate=extract(robot/'contact_linear_compensation.py','compensate_cartesian_path',env)
    terminal=extract(robot/'contact_sequence_precheck.py','contact_curve_terminal_collision',env)
    original_end=fk(case['checked_curve']['points'][-1]['positions'])
    seeds=[case]
    if ALL_EXISTING:
        for delivery in review['strict_completed_deliveries'][1:]:
            if not delivery.get('immutable_replay_reference'):continue
            sr=delivery['immutable_replay_reference'];sb=(Path(sr['store_root'])/sr['relative_path']).read_bytes();su=gzip.decompress(sb)
            assert sha(sb)==sr['gzip_sha256']and sha(su)==sr['object_sha256'];seeds.append(json.loads(su))
    valid=[r for r in materialized['rows']if r.get('registered_original_geometry_gates_ok')and (ALL_EXISTING or (r['angle_deg']==67.5 and np.linalg.norm(rotlog(np.array(r['final_matrices']['grasp'])[:3,:3]@original_end[:3,:3].T))<.5))]
    valid.sort(key=lambda r:-r['final_contact_band_extent_m'])
    results=[]
    for row in (valid if ALL_EXISTING else valid[:4]):
        out={k:row[k]for k in ['source_index','variant_index','angle_deg','tilt_deg','tilt_polarity','final_contact_band_extent_m','final_padded_jaw_gap_at_recorded_opening_m']}
        a=np.array(row['final_matrices']['approach']);b=np.array(row['final_matrices']['grasp'])
        assert np.max(np.abs(a[:3,:3]-b[:3,:3]))<1e-12
        path=RobotTrajectory();path.joint_trajectory.joint_names=list(fk.names)
        seedcase=min(seeds,key=lambda x:np.linalg.norm(rotlog(b[:3,:3]@fk(x['checked_curve']['points'][-1]['positions'])[:3,:3].T)))
        q=np.array(seedcase['checked_curve']['points'][0]['positions']);ik=[]
        out['seed_original_plan_id']=seedcase['binding']['plan_id']
        for i,old in enumerate(case['checked_curve']['points']):
            fraction=i/(len(case['checked_curve']['points'])-1)
            goal=b.copy();goal[:3,3]=(1-fraction)*a[:3,3]+fraction*b[:3,3]
            q,res=solve(fk,goal,q);ik.append(res)
            if not res['ok']:break
            point=JointTrajectoryPoint();point.positions=q.tolist();point.velocities=[0.]*6;point.accelerations=[0.]*6
            ns=old['time_from_start_ns'];point.time_from_start=Duration(ns//1000000000,ns%1000000000)
            path.joint_trajectory.points.append(point)
        out['ik_waypoints']=ik;out['ik_complete']=len(ik)==len(case['checked_curve']['points'])and all(r['ok']for r in ik)
        if not out['ik_complete']:results.append(out);continue
        out['new_offline_nominal_curve']=[dict(positions=p.positions,velocities=p.velocities,accelerations=p.accelerations,time_from_start_ns=p.time_from_start.to_nsec())for p in path.joint_trajectory.points]
        out['max_adjacent_joint_delta_rad']=float(np.max(np.abs(np.diff([p.positions for p in path.joint_trajectory.points],axis=0))))
        pose=Pose();quat=quaternion_from_matrix(b)
        pose.position.x,pose.position.y,pose.position.z=b[:3,3]
        pose.orientation.x,pose.orientation.y,pose.orientation.z,pose.orientation.w=quat
        old=case['following_sample'];bias=np.array(old['sdk_positions_rad'])-np.array(old['accepted_positions_rad'])
        virtual=np.array(path.joint_trajectory.points[0].positions)
        sample=dict(model_sha256=fk.model_sha256,joint_names=list(fk.names),accepted_positions_rad=virtual.tolist(),sdk_positions_rad=(virtual+bias).tolist())
        command,derivation=compensate(path,fk,sample,pose)
        derivation['virtual_nominal_start_positions_rad']=derivation.pop('measured_start_positions_rad')
        derivation['predicted_command_start_positions_rad']=derivation.pop('command_start_positions_rad')
        derivation.update(scope='frozen_historical_bias_counterfactual',future_following_verified=False,execution_authorized=False)
        out['compensation_derivation']=derivation;out['curves']={}
        for kind,curve in [('nominal',path),('frozen_bias_command',command)]:
            checks={}
            try:terminal(curve,fk,scene,g,case['opening_m']);checks['terminal_screen_ok']=True
            except guard.ObservationPathError as exc:checks.update(terminal_screen_ok=False,terminal_reason=str(exc),terminal_sample=getattr(exc,'contact_replay_sample',None))
            # This is a hypothetical stationary hold at the curve's own start,
            # NOT the historical current hold and NOT future measured state.
            hold=deepcopy(curve.joint_trajectory.points[0]);hold.velocities=[0.]*6;hold.accelerations=[0.]*6
            try:
                checks['continuous']=guard.validate_observation_trajectory(curve,scene,fk,g,case['opening_m'],hold)
                checks['continuous_ok']=True
            except guard.ObservationPathError as exc:checks.update(continuous_ok=False,continuous_reason=str(exc),continuous_sample=getattr(exc,'contact_replay_sample',None))
            out['curves'][kind]=checks
        results.append(out)
        print(json.dumps({k:out[k]for k in ['source_index','variant_index','angle_deg','tilt_deg','ik_complete']}),{k:v['continuous_ok']for k,v in out['curves'].items()},flush=True)
    report=dict(kind='GEN54_registered_local_counterfactual_IK_continuous_gripper_check',diagnostic_only=True,execution_authorized=False,physical_grip_verified=False,
        new_offline_curve_not_original_recorded_curve=True,production_IK_provider_called=False,whole_arm_collision_checked=False,
        fresh_pregrasp_feedback_required=True,actual_controller_bridge_checked=False,
        upstream_sha256=sha(upstream),original_receipt_reference=ref,model_sha256=fk.model_sha256,
        source_checks_sha256={name:sha((robot/name).read_bytes())for name in ['observation_path_guard.py','contact_sequence_precheck.py','contact_linear_compensation.py']},
        same_recorded_accepted_opening_m=case['opening_m'],original_fixed_collision_padding_unchanged=True,
        rows=results,guard_denied_attempts=attempts,ROS_initialized=False,sockets_allowed=False,subprocesses_allowed=False,
        elapsed_wall_sec=time.perf_counter()-start,elapsed_cpu_sec=time.process_time()-cpu)
    p=OUT/('registered_ik_continuous_all_existing.json'if ALL_EXISTING else 'registered_ik_continuous_counterexample.json');p.write_text(json.dumps(report,indent=2,default=serial)+'\n')
    print('OUTPUT',p,'SHA256',sha(p.read_bytes()),flush=True)
if __name__=='__main__':main()
