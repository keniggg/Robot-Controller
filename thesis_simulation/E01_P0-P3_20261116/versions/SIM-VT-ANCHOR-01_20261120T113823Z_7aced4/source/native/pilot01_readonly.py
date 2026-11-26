"""Zero-integration planner and final-reference auditing for one observation pilot."""
import argparse
import hashlib
from itertools import product
import json
import math
import os
from pathlib import Path
import subprocess
import sys
from types import SimpleNamespace

BASE = Path('/home/zhuyupei/ssd_data/大论文/E01_P0-P3_20261116/versions')
REUSE = BASE/'SIM-REUSE-01_20261119T012026Z_3b8ebc/source_snapshot/.worktrees/protocol-v3-upgrade'
CONF = BASE/'SIM-VT-FIXTURE-02_20261119T095348Z_f41a80/plans/native_stationary/native/native_configuration.json'
NAMES = [f'Joint{i}' for i in range(1, 7)]
DT = .002
MODEL = 'f2dc05fafac156151564496982ebadad54f828720a2fc76e673458cd1a8fae57'
EPOCH = 'SIM-VT-CONTROL-HANDOFF-01_20261120T042421Z_0b18bf_hold'


def need(condition, reason):
    if not condition:
        raise ValueError(reason)


def sha(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def write(path, record):
    with path.open('x', encoding='utf-8') as file:
        json.dump(record, file, ensure_ascii=False, allow_nan=False, indent=2)
        file.write('\n')
    return path


def ispass(field):
    return field is True or field == 'true'


def candidate_policy():
    return dict(candidate_deltas_j1_rad=[.025, -.025, .018, -.018, .035, -.035],
        selection_rule='first prespecified candidate passing calibrated frustum, displacement, original plan+retime, corridor, and final-reference checks',
        camera_translation_gate_m=[.003, .014], camera_orientation_gate_rad=[.01, .055],
        frustum_edge_margin_px=6., maximum_radial_camera_approach_toward_center_m=.015,
        joint_goal='single fixed base yaw; six other state quantities stay observed or fixed',
        native_velocity_scaling=.15, native_acceleration_scaling=.20, native_planning_time_s=2.5, time_budget_basis='0.8 s initial integration budget expired during 0.854 s native scene construction, zero solver calls, candidates and guards unchanged, original planner cap 5 s',
        initial_observe_steps=100, transition_steps=250, terminal_hold_steps=175, dt_s=DT,
        maximum_steps=5000, interpolation='original observation_path_guard Noetic coefficients with bounded C2 handoff and stationary endpoints',
        sensor_supervision_access='candidate static geometric frustum only; no detector, tracking, Q1 or control feature input')


class Native:
    def __init__(self, args, model, checkpoint, out):
        self.exe = args.native
        self.args = [str(args.native), str(args.root/'models/research/observed_state_measured_camera_collision.urdf'),
                     str(args.root/'models/research/alicia_original.srdf'), str(args.config), str(model.parent/'assets'),
                     str(checkpoint)]
        self.snapshot_sha = sha(checkpoint)
        self.out = out

    def request(self, name, kind, **parameters):
        query = dict(operation=kind, source_sha256=self.snapshot_sha, **parameters)
        write(self.out/(name+'_request.json'), query)
        proc = subprocess.run(self.args, input=json.dumps(query)+'\n', capture_output=True, text=True, timeout=60.)
        (self.out/(name+'_stderr.log')).write_text(proc.stderr)
        (self.out/(name+'_native.stdout')).write_text(proc.stdout)
        need(proc.returncode == 0, f'NATIVE_PROCESS_FAILED_{proc.returncode}:{proc.stderr[-600:]}')
        records = [json.loads(line.removeprefix('SIM_RESULT ') if hasattr(str, 'removeprefix') else line[11:])
                   for line in proc.stdout.splitlines() if line.startswith('SIM_RESULT ')]
        need(len(records)==1, 'NATIVE_ONE_RESULT_CONTRACT')
        write(self.out/(name+'_result.json'), records[0])
        need('error' not in records[0], 'NATIVE_QUERY_REJECTED:'+str(records[0].get('error')))
        return records[0]


class Preview:
    def __init__(self, model_path, source):
        import mujoco as mj
        import numpy as np
        self.mj, self.np = mj, np
        self.model = mj.MjModel.from_xml_path(str(model_path))
        self.data = mj.MjData(self.model)
        d, m = self.data, self.model
        self.camera = mj.mj_name2id(m, mj.mjtObj.mjOBJ_CAMERA, 'unknown_rgbd')
        need(mj.__version__=='3.2.3' and self.camera>=0 and m.nu==8 and m.nq==15 and m.nv==14,
             'FROZEN_MODEL_COMPILE_DIMS_OR_CAMERA_MISMATCH')
        restore = np.array(source['state'],dtype=np.float64)
        mj.mj_setState(m,d,restore,mj.mjtState.mjSTATE_INTEGRATION)
        restored = np.empty_like(restore)
        mj.mj_getState(m,d,restored,mj.mjtState.mjSTATE_INTEGRATION)
        need(restored.tobytes()==restore.tobytes(),'PREVIEW_SOURCE_RECOVERY_DIFFERED')
        self.qaddresses=np.array([m.jnt_qposadr[mj.mj_name2id(m,mj.mjtObj.mjOBJ_JOINT,j)] for j in NAMES])
        self.current_ctrl=d.ctrl.copy()
        self.source_qpos=d.qpos.copy()
        self.camera_range=(m.vis.map.znear*m.stat.extent,m.vis.map.zfar*m.stat.extent)
        c=self.camera
        width,height=m.cam_resolution[c]
        sensor_width,sensor_height=m.cam_sensorsize[c]
        fx,fy,ox,oy=m.cam_intrinsic[c]
        self.k=(float(fx*width/sensor_width),float(fy*height/sensor_height),
                float((width-1)/2-ox*width/sensor_width),
                float((height-1)/2+oy*height/sensor_height),int(width),int(height))
        target=next(o for o in source['world_objects'] if o['id']=='diagnostic_target')
        transform=np.array(target['transform']).reshape(4,4)
        self.target_center=transform[:3,3]
        corners=np.array(list(product((-1.,1.),repeat=3)))*np.array(target['size'])/2
        self.corners=corners@transform[:3,:3].T+self.target_center
        self.start_pos,self.start_rot=self.pose(self.source_qpos[self.qaddresses])

    def pose(self, arm):
        mj,m,d=self.mj,self.model,self.data
        d.qpos[self.qaddresses]=arm
        mj.mj_kinematics(m,d)
        mj.mj_comPos(m,d)
        mj.mj_camlight(m,d)
        need(d.ctrl.tobytes()==self.current_ctrl.tobytes(), 'PREVIEW_EDITED_REFERENCE')
        return d.cam_xpos[self.camera].copy(),d.cam_xmat[self.camera].reshape(3,3).copy()

    def inspect(self, arm, policy, *, candidate=True):
        np=self.np
        p,r=self.pose(arm)
        local=(self.corners-p)@r
        depth=-local[:,2]
        fx,fy,cx,cy,w,h=self.k
        uv=np.column_stack((cx+fx*local[:,0]/depth,cy-fy*local[:,1]/depth))
        gap=policy['frustum_edge_margin_px']
        travel=float(np.linalg.norm(p-self.start_pos))
        view=float(np.arccos(np.clip(float((-r[:,2])@(-self.start_rot[:,2])),-1,1)))
        orient=float(np.arccos(np.clip(.5*(np.trace(self.start_rot.T@r)-1.),-1,1)))
        toward=float(np.linalg.norm(self.target_center-self.start_pos)-np.linalg.norm(self.target_center-p))
        lo,hi=self.camera_range
        in_frustum=bool((lo<depth).all() and (depth<hi).all() and (uv>=gap).all() and (uv[:,0]<w-gap).all() and (uv[:,1]<h-gap).all())
        admissible=(in_frustum and policy['camera_translation_gate_m'][0]<=travel<=policy['camera_translation_gate_m'][1]
            and policy['camera_orientation_gate_rad'][0]<=orient<=policy['camera_orientation_gate_rad'][1]
            and toward<=policy['maximum_radial_camera_approach_toward_center_m'])
        return dict(kind='candidate_preview' if candidate else 'planned_reference_fk',observation_exposures=0,physics_steps=0,pass_frustum_policy=admissible,
            camera_id=self.camera,camera_world_pos_m=p.tolist(),camera_world_rotation=r.tolist(),
            optical_axis_world=(-r[:,2]).tolist(),frustum_all_box_corners=in_frustum,
            camera_translation_m=travel,camera_rotation_rad=orient,optical_axis_change_rad=view,
            camera_radial_approach_m=toward, projected_corner_bounds_px=[uv.min(axis=0).tolist(),uv.max(axis=0).tolist()],
            positive_axial_range_m=[float(depth.min()),float(depth.max())], K_nominal_geometric=self.k)


def normalize_trajectory(record):
    need(ispass(record.get('start_valid')) and ispass(record.get('goal_valid')) and ispass(record.get('solved')),
         'ORIGINAL_NATIVE_PLANNER_REJECTED')
    need(record['joint_names']==NAMES and int(record['dense_postcheck_count'])>0,'ORIGINAL_TRAJECTORY_DENSE_GUARD')
    points=[{k:float(v) if k=='time_from_start_sec' else list(map(float,v)) for k,v in p.items()} for p in record['points']]
    times=[p['time_from_start_sec'] for p in points]
    need(len(points)>=2 and times[0]==0. and all(y>x for x,y in zip(times,times[1:])), 'ORIGINAL_NONZERO_TIMESTAMPS_REQUIRED')
    need(not all(p['positions']==points[0]['positions'] for p in points[1:]), 'ORIGINAL_PATH_NOT_NONZERO')
    return points


def prepare_references(points, source, goal, conf, policy):
    import numpy as np
    from alicia_flexible_grasp.robot.observation_path_guard import segment_coefficients, _polynomial, _polynomial_bounds
    limits=[conf['joint_limits'][j] for j in NAMES]
    acl=np.array([x['max_acceleration'] for x in limits])
    params=conf['parameters']
    vl=np.array([min(x['max_velocity'],params.get('/robot/strict_execution_joint_velocity_limits_rad_s/'+j,
                          params['/robot/strict_execution_max_joint_velocity_rad_s'])) for j,x in zip(NAMES,limits)])
    observed=source['qpos'][:6]
    old=source['ctrl'][:6]
    need(points[0]['positions']==observed and points[-1]['positions']==goal, 'ORIGINAL_ENDPOINTS_DIFFER')
    lower=np.minimum(observed,goal)-5e-6
    upper=np.maximum(observed,goal)+5e-6
    need(all(np.all((p['positions']>=lower)&(p['positions']<=upper)) for p in points),
         'NATIVE_PATH_DEVIATES_FROM_FROZEN_SMALL_YAW_CORRIDOR')
    observe=policy['initial_observe_steps']
    transition=observe+policy['transition_steps']
    finish=transition+math.ceil(points[-1]['time_from_start_sec']/DT)
    end=finish+policy['terminal_hold_steps']
    need(end <= policy['maximum_steps'],'FINAL_REFERENCE_OUTSIDE_FROZEN_BUDGET')
    base_bounds=np.minimum(np.minimum(old,observed),goal)-5e-6
    peak_bounds=np.maximum(np.maximum(old,observed),goal)+5e-6
    def boundary(q):
        return SimpleNamespace(positions=q,velocities=[0.]*6,accelerations=[0.]*6)
    def native(p):
        return SimpleNamespace(positions=p['positions'],velocities=p['velocities'],accelerations=p['accelerations'])
    def piece(start,h,first,last,phase):
        c=segment_coefficients(first,last,h,6)
        dv=c[:,1:]*np.arange(1,6)/h
        da=dv[:,1:]*np.arange(1,5)/h
        vpk=np.zeros(6)
        apk=np.zeros(6)
        for k in range(32):
            lo,hi=k/32,(k+1)/32
            ab,bb=_polynomial_bounds(c,lo,hi)
            xb,yb=_polynomial_bounds(dv,lo,hi)
            x2,y2=_polynomial_bounds(da,lo,hi)
            need(np.all(ab>=base_bounds) and np.all(bb<=peak_bounds), 'ORIGINAL_SPLINE_LEFT_OBSERVATION_CORRIDOR')
            vpk=np.maximum(vpk,np.maximum(abs(xb),abs(yb)))
            apk=np.maximum(apk,np.maximum(abs(x2),abs(y2)))
        need(np.all(vpk<=vl) and np.all(apk<=acl), 'ORIGINAL_SPLINE_DERIVATIVE_BOUND')
        return dict(start_elapsed_s=start,duration_s=h,end_elapsed_s=start+h,phase=phase,c=c,dv=dv,da=da,
                    visual_velocity_bound_rad_s=vpk.tolist(),visual_acceleration_bound_rad_s2=apk.tolist())
    sections=[piece(observe*DT,policy['transition_steps']*DT,boundary(old),boundary(observed),'transition')]
    for i,(a,b) in enumerate(zip(points,points[1:])):
        lo=a['time_from_start_sec']
        hi=b['time_from_start_sec']
        first=boundary(a['positions']) if i==0 else native(a)
        last=boundary(b['positions']) if i==len(points)-2 else native(b)
        sections.append(piece(transition*DT+lo,hi-lo,first,last,'motion'))
    samples=[]
    for step in range(end+1):
        sec=step*DT
        if step<=observe or step>=finish:
            phase,q,v,a=('initial_observe',old,[0.]*6,[0.]*6) if step<=observe else ('terminal_hold',goal,[0.]*6,[0.]*6)
        elif step==transition:
            phase,q,v,a='transition',observed,[0.]*6,[0.]*6
        else:
            active=next(x for x in sections if sec<x['end_elapsed_s'])
            normalized=np.clip((sec-active['start_elapsed_s'])/active['duration_s'],0.,1.)
            phase=active['phase']
            q,v,a=(_polynomial(active[k], normalized).tolist() for k in ('c','dv','da'))
        samples.append(dict(step=step, elapsed_simulation_s=sec, phase=phase,
            arm_position_rad=q,arm_velocity_rad_s=v,arm_acceleration_rad_s2=a))
    q=np.array([s['arm_position_rad'] for s in samples])
    need(np.all(abs(np.diff(q,axis=0))/DT<=vl+1e-8) and np.all(abs(np.diff(q,n=2,axis=0))/DT**2<=acl+1e-6),
         'FINAL_2MS_POSITION_DIFFERENCES_OUTSIDE_LIMIT')
    clean=[{k:v.tolist() if isinstance(v,np.ndarray) else v for k,v in s.items()} for s in sections]
    return dict(schema=1,source_group_id=source['source_group_id'],continuation_of=EPOCH,
        dt_s=DT,steps=end,source_step=228,source_time_s=source['simulation_time_s'],
        samples=samples,joint_names=NAMES,fixed_finger_ctrl_m=source['ctrl'][6:],
        limits=dict(arm_velocity_rad_s=vl.tolist(),arm_acceleration_rad_s2=acl.tolist()),
        checkpoints=dict(transition_end=transition,motion_mid=(transition+finish)//2,end=end),
        trajectory_segments=clean,
        endpoint_derivatives='zero qdot/qddot at both bridge endpoints and native-motion ends (original Noetic polynomial; native timetags retained)',
        native_retiming_untouched_archive='chosen_candidate native result', duration_s=end*DT,
        phase_boundaries=dict(initial_observe_end=observe,transition_end=transition,native_motion_end=finish,end=end))


def main(args):
    need(os.environ.get('INTEGRATED_SANDBOX')=='1','ORIGINAL_ISOLATION_REQUIRED')
    os.environ['MUJOCO_GL'] = 'disable'
    sys.path[:0]=[str(REUSE/'.runtime/mujoco-3.2.3'),str(REUSE/'src/alicia_flexible_grasp_supervisor/src')]
    out=Path(os.environ['SIMULATION_VALIDATION_OUTPUT'])
    checkpoint=args.root/'evidence/observed_start.json'
    model=args.root/'models/frozen_scene/model.xml'
    conf=json.loads(args.config.read_bytes())
    source=json.loads(checkpoint.read_bytes())
    need(sha(model)==MODEL and source['model_sha256']==MODEL and source['run_id']==EPOCH
         and source['source_step']==228 and source['ctrl'][6:]==[-.025,.025], 'FROZEN_SOURCE_SCOPE')
    policy=candidate_policy()
    write(out/'candidate_policy.json',policy)
    native=Native(args,model,checkpoint,out)
    observed=native.request('actual_source','check')
    need(ispass(observed['start_valid']) and ispass(observed['valid']), 'ACTUAL_8_DOF_STATE_REJECTED')
    preview=Preview(model,source)
    previews=[]
    for i,delta in enumerate(policy['candidate_deltas_j1_rad'],1):
        goal=source['qpos'][:6].copy()
        goal[0]+=delta
        item=dict(candidate_id=f'candidate_{i:02}', delta_joint1_rad=delta,goal_rad=goal)
        item.update(preview.inspect(goal,policy))
        previews.append(item)
    write(out/'candidate_previews.json',dict(source_sha256=sha(checkpoint),mujoco_model_sha256=MODEL,
        start_camera_world_pos_m=preview.start_pos.tolist(),start_camera_world_rotation=preview.start_rot.tolist(),
        candidates=previews,no_rendering=True,no_yolo=True))
    attempts=[]
    for candidate in previews:
        name=candidate['candidate_id']
        if not candidate['pass_frustum_policy']:
            attempts.append(dict(candidate_id=name,status='CANDIDATE_STATIC_FRUSTUM_OR_SCALE_REJECT'))
            continue
        try:
            plan=native.request(name+'_plan','plan',goal=candidate['goal_rad'],
                planning_time_sec=policy['native_planning_time_s'], velocity_scaling=policy['native_velocity_scaling'],
                acceleration_scaling=policy['native_acceleration_scaling'])
            points=normalize_trajectory(plan)
            references=prepare_references(points,source,candidate['goal_rad'],conf,policy)
            final_rows=[s['arm_position_rad'] for s in references['samples']]
            query_name=name+'_verify_references'
            verified=native.request(query_name,'verify_references',reference_positions=final_rows)
            checks=verified['reference_checks']
            need(ispass(verified['verified']) and len(checks)==len(final_rows)
                 and all(ispass(c['valid']) and c['positions'] is not None and int(c['step'])==i
                         and list(map(float,c['positions']))==q
                         for i,(c,q) in enumerate(zip(checks,final_rows))), 'POST_TRANSITION_REFERENCE_FCL_REJECTED')
            camera_path=[]
            for step,sample in enumerate(references['samples']):
                cam=preview.inspect(sample['arm_position_rad'],policy,candidate=False)
                need(cam['frustum_all_box_corners'] and cam['camera_radial_approach_m']<=policy['maximum_radial_camera_approach_toward_center_m'],
                     'FINAL_REFERENCE_FRUSTUM_OR_RADIAL_APPROACH_REJECTED')
                row=dict(step=step,phase=sample['phase'],elapsed_simulation_s=sample['elapsed_simulation_s'],
                         camera_world_pos_m=cam['camera_world_pos_m'],camera_world_rotation=cam['camera_world_rotation'],
                         optical_axis_world=cam['optical_axis_world'],camera_translation_m=cam['camera_translation_m'],
                         camera_rotation_rad=cam['camera_rotation_rad'],frustum_all_box_corners=cam['frustum_all_box_corners'],
                         camera_radial_approach_m=cam['camera_radial_approach_m'])
                camera_path.append(row)
            camera_file=write(out/'reference_camera_fk.json',dict(source_sha256=sha(checkpoint),model_sha256=MODEL,
                chosen_candidate=name,camera_name='unknown_rgbd',method='MuJoCo static forward kinematics of final reference, separate MjData',
                physical_steps=0, observation_exposures=0, samples=camera_path))
            path=write(out/'native_trajectory.json',dict(joint_names=NAMES,points=points,planner='original source1562 OMPL RRTConnect',
                retiming='original source1562 MoveIt IPTP',original_dense_discrete_path_checks=int(plan['dense_postcheck_count'])))
            reference=write(out/'reference_trajectory.json',references)
            result=dict(status='PASS',reference_sha256=sha(reference),source_sha256=sha(checkpoint),model_sha256=MODEL,
                source_step=228,source_time_s=source['simulation_time_s'],checked_reference_count=len(final_rows),
                original_native_planned=True,original_native_retimed=True,post_transition_dense_fcl_pass=True,
                all_reference_fcl_valid=True, chosen_candidate=name, native_trajectory_duration_s=points[-1]['time_from_start_sec'],
                path_sha256=sha(path),reference_camera_fk_sha256=sha(camera_file),native_binary_sha256=sha(args.native),native_kinematics='original KDL initialized and original MoveIt RobotState FK; preset joint-space yaw target',
                motion_scope='single bounded non-contact research component; discrete FCL, not CCD',
                observed_finger_positions_held_in_fcl_m=source['qpos'][6:8],
                original_signed_finger_command_fixed_m=source['ctrl'][6:],
                min_world_distance_m=float(verified['min_world_distance_m']),min_self_distance_m=float(verified['min_self_distance_m']),
                native_request_sha256=sha(out/(query_name+'_request.json')),native_result_sha256=sha(out/(query_name+'_result.json')),
                plan_result_sha256=sha(out/(name+'_plan_result.json')),
                const_target_world_from_source=True,hardware_connected=False,physical_steps=0)
            attempts.append(dict(candidate_id=name,status='SELECTED'))
            already={a['candidate_id'] for a in attempts}
            attempts.extend(dict(candidate_id=c['candidate_id'],status='NOT_CHECKED_NATIVE_AFTER_FIRST_PASS')
                            for c in previews if c['candidate_id'] not in already)
            write(out/'candidate_attempts.json',attempts)
            write(out/'native_admission.json',result)
            print(json.dumps(result,ensure_ascii=False),flush=True)
            return
        except (KeyError, ValueError, subprocess.TimeoutExpired) as problem:
            attempts.append(dict(candidate_id=name,status='REJECT',reason=str(problem)))
    write(out/'candidate_attempts.json',attempts)
    write(out/'native_admission.json',dict(status='BLOCKED',actual_physics_steps=0))
    raise RuntimeError('NATIVE_OBSERVATION_ADMISSION_BLOCKED')


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--root',type=Path,required=True)
    p.add_argument('--native',type=Path,required=True)
    p.add_argument('--config',type=Path,default=CONF)
    main(p.parse_args())
