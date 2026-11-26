"""Recover the immutable integration state and recompute only derived quantities."""
import argparse
import hashlib
import json
import os
from pathlib import Path
import sys

from simulation_validation.cad_aperture import CadAperture


def sha(path):
    h=hashlib.sha256()
    with path.open('rb') as f:
        for chunk in iter(lambda:f.read(1024*1024),b''):
            h.update(chunk)
    return h.hexdigest()


def read(path):
    return json.loads(path.read_bytes())


def main():
    ap=argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--root',type=Path,required=True)
    args=ap.parse_args()
    if os.environ.get('INTEGRATED_SANDBOX')!='1':
        raise RuntimeError('Original offline isolation is required')
    root=args.root
    sys.path.insert(0,str(root/'runtime/worktree/.runtime/mujoco-3.2.3'))
    import numpy as np
    os.environ["MUJOCO_GL"]="disable"  # No renderer in this zero-step replay.
    import mujoco as mj
    cfg=read(root/'configs/restore_inputs_v3.json')
    out=Path(os.environ['SIMULATION_VALIDATION_OUTPUT'])
    def need(ok, reason):
        if not ok:
            raise ValueError(reason)
    def inputs(key):
        x=cfg[key]
        p=root/x['local_path']
        need(sha(p)==x['sha256'],key+' hash mismatch')
        return p
    for x in cfg['assets']:
        need(sha(root/x['local_path'])==x['sha256'],'asset hash mismatch')
    model=inputs('model')
    s=read(inputs('snapshot')); r=read(inputs('restore')); receipt=read(inputs('result')); f=read(inputs('fixture'))
    scene=read(inputs('fixture_scene'))
    old_native=read(inputs('native_rejection'))
    need(sha(model)==s['model_sha256']==r['model_sha256']==f['model']['sha256'],'model identity differs')
    need(s['passed'] and r['status']=='POST_SETTLE_REVALIDATION_PASS' and not r['execution_authority']
        and receipt['passed'] and receipt['steps']==s['source_step']==r['source_step']==128
        and receipt['snapshot']['sha256']==cfg['snapshot']['sha256']==r['snapshot']['sha256']
        and f['scene']['sha256']==s['scene']['sha256']==cfg['fixture_scene']['sha256']
        and cfg['fixture']['sha256']==s['fixture']['sha256']
        and f['allowed_pair']==['base_link','observed_support']
        and old_native['raw_native_response']['error']=='50mm aperture exceeded','frozen identity fails')
    need(s['window']['sample_boundaries']==101 and abs(s['window']['duration_s']-.2)<1e-12,'stationarity evidence missing')
    need(mj.__version__=='3.2.3','MuJoCo version mismatch')
    m=mj.MjModel.from_xml_path(str(model)); d=mj.MjData(m)
    spec=mj.mjtState.mjSTATE_INTEGRATION
    state=np.asarray(s['state'],dtype=np.float64)
    need(int(spec)==s['state_spec'] and state.shape==(mj.mj_stateSize(m,spec),)
         and np.isfinite(state).all(),'state spec, shape or finite mismatch')
    mj.mj_setState(m,d,state,spec)
    restored=np.empty_like(state)
    mj.mj_getState(m,d,restored,spec)
    need(restored.tobytes()==state.tobytes(),'integration vector differs after import')
    fields=('qpos','qvel','act','ctrl','qacc_warmstart','mocap_pos','mocap_quat','qfrc_applied',
            'xfrc_applied','eq_active','userdata','plugin_state')
    frozen={k:getattr(d,k).copy() for k in fields}
    need(all(np.array_equal(frozen[k],s[k]) for k in ('qpos','qvel','ctrl'))
         and d.time==s['source_simulated_seconds']==r['source_time_preserved'],'state or clock readback differs')
    need(not np.any(d.qfrc_applied) and not np.any(d.xfrc_applied),'external force is present')
    mj.mj_forward(m,d)
    need(d.time==s['source_simulated_seconds'] and all(np.array_equal(getattr(d,k),v)
         for k,v in frozen.items() if k!='qacc_warmstart'),'persistent state changed')
    need(not any(w.number for w in d.warning),'numerical warning')
    after=np.empty_like(state)
    mj.mj_getState(m,d,after,spec)
    def obj(kind,name):
        idx=mj.mj_name2id(m,kind,name)
        need(idx>=0,'missing '+name)
        return idx
    J=mj.mjtObj.mjOBJ_JOINT; B=mj.mjtObj.mjOBJ_BODY; A=mj.mjtObj.mjOBJ_ACTUATOR; G=mj.mjtObj.mjOBJ_GEOM
    names=[f'Joint{i}' for i in range(1,7)]+['left_finger','right_finger']
    rows={}
    for name in names:
        j=obj(J,name); b=int(m.jnt_bodyid[j]); q=int(m.jnt_qposadr[j]); v=int(m.jnt_dofadr[j])
        a=obj(A,name+'_act')
        need(int(m.actuator_trnid[a,0])==j,'actuator/joint binding differs')
        rows[name]=dict(joint_id=j, qpos_address=q,qvel_address=v,actuator_id=a,
            body=mj.mj_id2name(m,B,b), qpos=float(d.qpos[q]), qvel=float(d.qvel[v]),
            unit='m' if name.endswith('finger') else 'rad', joint_range=m.jnt_range[j].tolist(),
            joint_limited=bool(m.jnt_limited[j]), joint_axis_body=m.jnt_axis[j].tolist(),
            joint_axis_world=d.xaxis[j].tolist(), joint_offset_body_m=m.jnt_pos[j].tolist(),
            joint_anchor_world_m=d.xanchor[j].tolist(), body_offset_parent_m=m.body_pos[b].tolist(),
            body_orientation_parent_wxyz=m.body_quat[b].tolist(),
            ctrl=float(d.ctrl[a]), actuator_ctrl_range=m.actuator_ctrlrange[a].tolist(),
            actuator_force=float(d.actuator_force[a]),actuator_force_range=m.actuator_forcerange[a].tolist(),
            position_minus_ctrl=float(d.qpos[q]-d.ctrl[a]))
    rr=r['recomputed']
    for key,expected in [('qpos',rr['robot_qpos']),('qvel',rr['robot_qvel']),('ctrl',rr['actuator_position_reference']),
                         ('actuator_force',rr['actuator_force'])]:
        need([rows[n][key] for n in names]==expected,'recomputed '+key+' differs')
    target=obj(B,'diagnostic_target'); free=obj(J,'diagnostic_target_free')
    freeq=int(m.jnt_qposadr[free]); freev=int(m.jnt_dofadr[free]); target_g=obj(G,'target_obb')
    def transform(g):
        t=np.eye(4); t[:3,:3]=d.geom_xmat[g].reshape(3,3); t[:3,3]=d.geom_xpos[g]; return t.ravel().tolist()
    need(transform(target_g)==r['native_projection']['diagnostic_target']['transform']
        and d.xpos[target].tolist()==rr['target_pos_m'] and d.xquat[target].tolist()==rr['target_quaternion_wxyz'],
        'target geometry differs')
    table=obj(G,'carton_work_support_geom'); pedestal=obj(G,'fixed_base_mount_geom')
    world=[]
    for uid,g in [('observed_support',pedestal),('carton_work_support',table)]:
        x=next(z for z in r['fixture_geometry'] if z['id']==uid)
        need(x['geom_id']==g and d.geom_xpos[g].tolist()==x['pos_m'] and
             (2*m.geom_size[g]).tolist()==x['size_m'] and
             np.array_equal(d.geom_xmat[g],np.eye(3).ravel()),uid+' mismatch')
        world.append(dict(id=uid,transform=transform(g),size_m=(2*m.geom_size[g]).tolist()))
    fingers=[obj(B,'Link7'),obj(B,'Link8')]; palm=obj(B,'Link6'); meshes=[]
    for b in fingers:
        pieces=[]
        for g in range(m.ngeom):
            if int(m.geom_bodyid[g])!=b or not (m.geom_contype[g] or m.geom_conaffinity[g]):continue
            need(int(m.geom_type[g])==int(mj.mjtGeom.mjGEOM_MESH),'finger collision mesh differs')
            i=int(m.geom_dataid[g]); start=int(m.mesh_vertadr[i]); end=start+int(m.mesh_vertnum[i])
            pieces.append((g,m.mesh_vert[start:end].copy()))
        meshes.append(pieces)
    gap=CadAperture(mj,np,m,palm,fingers,meshes,d).measure(d)
    need(abs(gap-rr['opening_m'])<=1e-14 and rr['opening_m']==r['native_projection']['CAD_aperture_m'],'CAD aperture mismatch')
    contacts=[]
    for i in range(d.ncon):
        c=d.contact[i]; fi=np.empty(6); mj.mj_contactForce(m,d,i,fi)
        g1,g2=int(c.geom1),int(c.geom2); normal=c.frame[:3].copy()
        efc=int(c.efc_address)
        support={g1,g2}=={target_g,table}
        force_up=float(normal[2]*fi[0]*(1 if g1==table else -1)) if support and efc>=0 else None
        contacts.append(dict(geom1=g1,geom2=g2,distance_m=float(c.dist),efc_address=efc,
            constraint_type=int(d.efc_type[efc]) if 0<=efc<d.nefc else None,
            pos_m=c.pos.tolist(),normal=normal.tolist(),force_torque=fi.tolist(),support_force_up_n=force_up))
    up=[x['support_force_up_n'] for x in contacts if x['support_force_up_n'] is not None]
    need(len(up)==4 and all(x>0 for x in up) and sum(up)==rr['support_force_up_n'],'support force mismatch')
    depth=max(-x['distance_m'] for x in contacts if x['support_force_up_n'] is not None)
    need(depth==rr['support_penetration_m'],'support contact depth differs')
    value=dict(status='STATE_RESTORE_IDENTITY_PASS',mode='POST_SETTLE_SOURCE_AUDIT',cold_start_guard_called=False,
        execution_authority=False,physics_integrations=0, forward_calls=1,mujoco_version=mj.__version__,
        source_run_id=s['source_run_id'],source_step=s['source_step'], simulation_time_s=float(d.time),
        model_sha256=sha(model), scene_sha256=s['scene']['sha256'], fixture_sha256=s['fixture']['sha256'],
        source_window=s['window'], source_integrated_state=state.tolist(),
        readback_integrated_state=restored.tolist(), post_forward_integrated_state=after.tolist(),
        state_spec=int(spec), state_vector_size=int(state.size),
        exact_full_vector_on_import=True, exact_full_vector_after_forward=after.tobytes()==state.tobytes(),
        post_forward_changed_state_indices=np.flatnonzero(after.view('uint64')!=state.view('uint64')).tolist(),
        persistent_state={k:v.tolist() for k,v in frozen.items()},
        source_references=cfg, warnings=[int(w.number) for w in d.warning], robot_joints=rows,
        carton_free_joint=dict(joint_id=free, qpos_address=freeq,qvel_address=freev,
            qpos=d.qpos[freeq:freeq+7].tolist(), qvel=d.qvel[freev:freev+6].tolist(),
            name='diagnostic_target_free',current_world_geom=r['native_projection']['diagnostic_target']),
        world_objects=world, historical_fixture_valid_until=f['expires_utc'],fixture_used_as_authorization=False,
        historical_world_ids=[x['id'] for x in scene['objects']],
        total_nominal_command_stroke_m=float(d.ctrl[rows['right_finger']['actuator_id']]-d.ctrl[rows['left_finger']['actuator_id']]),
        signed_joint_separation_coordinate_m=rows['right_finger']['qpos']-rows['left_finger']['qpos'],
        cad_collision_mesh_projection_gap_m=gap, archived_cad_projection_gap_m=rr['opening_m'], cad_projection_difference_m=gap-rr['opening_m'], contacts=contacts,upward_support_force_n=sum(up),support_depth_m=depth)
    with (out/'restore_identity.json').open('x',encoding='utf-8') as stream:
        json.dump(value,stream,ensure_ascii=False,indent=2,allow_nan=False)
        stream.write('\n')


if __name__=='__main__':
    main()
