"""Original MuJoCo IK + real offline MoveIt/FCL endpoint probe, sensors only.

Loads robot CAD, never the experiment world/model or private target truth.
This does not grant path/execution authority or replace the task state machine.
"""
import argparse
import json
import os
from pathlib import Path
import subprocess
import time
import xml.etree.ElementTree as ET

from .a_dynamic_model import load_engine,WORKSPACE
from .evidence import reference,write_new,read_json,plain
from .unknown_packet import load_packet

URDF=WORKSPACE/'.runtime/candidate_models/expanded_metric_20260929/alicia_expanded_metric_candidate.urdf'
SRDF=WORKSPACE/'src/real-arm/alicia_d_moveit/config/alicia_d_descriptions.srdf'
URDF_SHA='7812d6b69e854ed9f37b4e3cbd813ecd53dab3504065b2d04d287abc6fd852e0'


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    for name in ('packet','estimates','build-result'):
        parser.add_argument('--'+name,type=Path,required=True)
    args=parser.parse_args()
    if os.environ.get('INTEGRATED_SANDBOX')!='1':raise RuntimeError('kernel isolation required')
    out=Path(os.environ['SIMULATION_VALIDATION_OUTPUT'])
    mj,np,engine=load_engine();meta,arrays=load_packet(args.packet)
    geometry=json.loads((args.estimates/'estimated_geometry.json').read_bytes())
    proposals=json.loads((args.estimates/'estimated_candidates.json').read_bytes())
    if proposals['sensor_stamp_ns']!=meta['stamp_ns'] or not geometry['ok']:
        raise ValueError('same-source estimates required')
    if reference(URDF)['sha256']!=URDF_SHA:raise ValueError('confirmed A robot model identity changed')
    build=read_json(reference(args.build_result));binary=Path(build['binary']['path'])
    if reference(binary)['sha256']!=build['binary']['sha256'] or reference(WORKSPACE/'simulation_validation/moveit_scene_probe.cpp')['sha256']!=build['source']['sha256']:
        raise ValueError('MoveIt binary/source identity changed')
    xml=ET.parse(URDF).getroot();assets=out/'assets';assets.mkdir();asset_refs={}
    for element in xml.findall('.//mesh'):
        original=element.get('filename');prefix='package://alicia_d_descriptions/meshes/'
        if not original.startswith(prefix) or '/' in original[len(prefix):]:raise ValueError('unbound A robot asset')
        source=WORKSPACE/'src/real-arm/alicia_d_descriptions/meshes'/original[len(prefix):]
        dest=assets/source.name
        if not dest.exists():dest.write_bytes(source.read_bytes())
        asset_refs[source.name]=reference(source)
        if reference(dest)['sha256']!=asset_refs[source.name]['sha256']:raise ValueError('robot asset copy differs')
        element.set('filename',source.name)
    xml.find('mujoco/compiler').set('meshdir',str(assets))
    robot=out/'robot_only_mujoco.urdf';robot.write_text(ET.tostring(xml,encoding='unicode'))
    model=mj.MjModel.from_xml_path(str(robot));data=mj.MjData(model)
    names=['Joint%d'%i for i in range(1,7)]
    joints=[mj.mj_name2id(model,mj.mjtObj.mjOBJ_JOINT,name) for name in names]
    for j,q in zip(joints,arrays['joint_positions']):data.qpos[model.jnt_qposadr[j]]=q
    for name,q in [('left_finger',-.0225),('right_finger',.0225)]:
        data.qpos[model.jnt_qposadr[mj.mj_name2id(model,mj.mjtObj.mjOBJ_JOINT,name)]]=q
    mj.mj_forward(model,data)
    backend=engine.MujocoDigitalTwinBackend(ros_sync_joint_states=False);backend._mujoco=mj
    ids=dict(arm_joints=joints,left_body=mj.mj_name2id(model,mj.mjtObj.mjOBJ_BODY,'Link7'),
        right_body=mj.mj_name2id(model,mj.mjtObj.mjOBJ_BODY,'Link8'),orientation_body=mj.mj_name2id(model,mj.mjtObj.mjOBJ_BODY,'Link6'))
    from alicia_flexible_grasp.robot.observation_path_guard import SerialUrdfFk
    fk=SerialUrdfFk(URDF.read_text(),names)
    initial_fk=fk(arrays['joint_positions'])
    error=float(np.linalg.norm(initial_fk[:3,3]-backend._gripper_center(data,ids)))
    center_offset_tool=initial_fk[:3,:3].T@(backend._gripper_center(data,ids)-initial_fk[:3,3])
    orientation_error=float(np.max(np.abs(initial_fk[:3,:3]-data.xmat[ids['orientation_body']].reshape(3,3))))
    if orientation_error>1e-8:raise ValueError('A tool/palm orientation convention differs')
    for element in xml.findall('.//mesh'):
        element.set('filename','file://'+str(assets/element.get('filename')))
    moveit_robot=out/'robot_only_moveit.urdf';moveit_robot.write_text(ET.tostring(xml,encoding='unicode'))
    candidates=proposals['candidates']
    if not 1<=len(candidates)<=256:raise ValueError('bounded estimated candidates required')
    count=min(len(candidates),24); rows=[];states=[arrays['joint_positions'].tolist()]
    started=time.monotonic()
    criteria=dict(max_candidate_probes=24,max_ik_iterations=240,position_tolerance_m=.005,
        orientation_tolerance_rad=.16,scope='existing IK defaults; endpoint collision only, no continuous path proof',
        maximum_wall_sec=60.,pose_source='original production local proposals on sensor RGB-D',
        robot=reference(URDF),srdf=reference(SRDF),source=reference(Path(__file__)),
        assets=asset_refs,ik_source=reference(WORKSPACE/'tools/mujoco_digital_twin_server.py'),
        consumer_estimates=[reference(args.estimates/'estimated_geometry.json'),reference(args.estimates/'estimated_candidates.json')],
        sensor=reference(args.packet/'sensor.json'),fcl_build=reference(args.build_result),
        ik_center_offset_from_tool0_m=center_offset_tool.tolist(),
        ik_center_offset_source='computed from same robot-only URDF at the actual seed; tool0 is not mean finger-body origin',
        gripper_mapping='robot URDF finger displacement +/-0.0225m for 45mm initial aperture; not SDK public gap coordinates')
    write_new(out/'configuration_criteria.json',criteria)
    for index,candidate in enumerate(candidates[:count]):
        if time.monotonic()-started>60:rows.append(dict(index=index,status='probe_budget_exhausted'));break
        pose=np.asarray(candidate['T_base_tool0']);before=data.qpos.copy();tick=time.perf_counter()
        solved=backend._solve_ik(model,data,pose[:3,3]+pose[:3,:3]@center_offset_tool,pose[:3,:3],ids)
        if not np.array_equal(before,data.qpos):raise RuntimeError('IK modified source state')
        row=dict(index=index,solution=plain(solved),wall_sec=time.perf_counter()-tick,source_stamp_ns=meta['stamp_ns'],
            required_open_width_m=candidate['required_open_width_m'],status='ik_passed' if solved['success'] else 'ik_failed')
        if solved['success']:
            row['moveit_state_index']=len(states);states.append(solved['joint_positions'])
        rows.append(row)
    query=dict(support_plane=geometry['support_normal_base']+[geometry['support_offset_m']],
        estimated_object_size=geometry['size_xyz_m'],estimated_object_center=geometry['center_base'],
        estimated_object_rotation_row_major=np.asarray(geometry['axes_base']).reshape(-1).tolist(),
        right_finger_position_m=.0225,states=states)
    write_new(out/'moveit_query.json',query)
    tick=time.monotonic()
    result=subprocess.run([str(binary),str(moveit_robot),str(SRDF),str(out/'moveit_query.json'),str(out/'moveit_result.json')],
        stdout=subprocess.PIPE,stderr=subprocess.STDOUT,text=True,timeout=30)
    (out/'moveit.log').write_text(result.stdout)
    if result.returncode:raise RuntimeError('offline MoveIt/FCL failed: '+result.stdout[-1000:])
    fcl=json.loads((out/'moveit_result.json').read_text());fcl_wall=time.monotonic()-tick
    for row in rows:
        if 'moveit_state_index' not in row:continue
        observed=fcl['states'][row['moveit_state_index']]
        row['moveit_endpoint']=observed
        row['status']='collision_free_endpoint_only' if observed['collision']=='false' and observed['bounds']=='true' else 'endpoint_collision_or_limit'
    report=dict(schema=1,kind='real_robot_model_IK_and_MoveIt_FCL_probe',run_id=meta['run_id'],
        sources=criteria,candidates=rows,initial_fcl_state=fcl['states'][0],
        candidate_total=len(candidates),candidate_attempted=len(rows),tcp_convention_error_m=error,
        ik_passed=sum(r.get('solution',{}).get('success',False) for r in rows),
        collision_free_endpoints=sum(r['status']=='collision_free_endpoint_only' for r in rows),
        wall_sec=time.monotonic()-started,moveit_wall_sec=fcl_wall,
        real_mj_step_calls=0,path_planned=False,execution_authority=False,full_task_end_to_end=False,
        hardware_connected=False,ros_master_connected=False,world_truth_received=False)
    write_new(out/'results.json',report)
    (out/'events.jsonl').write_text(''.join(json.dumps(dict(event='endpoint_probed',**r))+'\n' for r in rows))
    (out/'trajectory.jsonl').write_text('')
    (out/'analysis_summary.md').write_text('原生产 IK + 真实 MoveIt/FCL 端点检查；未规划连续路径或执行抓取。\n\n'+json.dumps({k:v for k,v in report.items() if k not in ('sources','candidates','initial_fcl_state')},ensure_ascii=False,indent=2)+'\n')
    print(json.dumps({k:v for k,v in report.items() if k not in ('sources','candidates','initial_fcl_state')},ensure_ascii=False))


if __name__=='__main__':main()
