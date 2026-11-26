"""Read frozen qpos/mocap into fresh model and compute kinematics only."""
import argparse
import hashlib
import json
import os
from pathlib import Path
import sys

MODEL_SHA = 'f2dc05fafac156151564496982ebadad54f828720a2fc76e673458cd1a8fae57'
SNAP_SHA = '842f4a92b8be32bf86d3b13a89c1d37fd0b4742e0a0ba429d48b5a97977a090f'
BASELINE = 'SIM-VT-SETTLE-03_20261119T161332Z_970a5b_physical'
CONTROLS = tuple('Joint%d' % i for i in range(1, 7)) + ('left_finger', 'right_finger')
BODY_NAMES = tuple('Link%d' % i for i in range(1, 9))
ASSET_SHA = {
    'base_link.STL': '32310d1b2a556da303235b6bb322cac9854ab942554993df50bc81dfc6e3751f',
    'Link1.STL': '00ebc589d18069853db01988083deddad2f8f4544df2c4cd10d5fc56da403cc8',
    'Link2.STL': '52720425532822c71f0c71c4372f3a198e21095b4238f2dac3cc75a4013ec740',
    'Link3.STL': 'ac7a05ab3b75e8f244a28d0ca886338e45acd30e992f5489ae033573f590b62f',
    'Link4.STL': 'd71631f2276387d6f096388edaabf2cf6b6ad081f78768ab72ad02cd31b33d07',
    'Link5.STL': 'd96dc8d494f05feac03b1f22f749f951542dd521b1c8a3234646a2c1035f9f2c',
    'Link6.STL': '4a27d9c31bce70799bda15268007741ef18b0f929aa3d5e810f90edc51e940ac',
    'Link7.STL': 'ff006151147d25c431d868fc6a0f46b96275690d30526d13c741ffe51ac6fcea',
    'Link8.STL': 'fd49b1a4c9ecf39854d0de1ee3645239aae2427cca6ce7a24b195bf041c6098e',
    'Grasp_base_measured_camera.STL': '07e4d4e1438f859511e38f6978e03347dda50ef204312dd1e5cfb4220f8036e7',
    'source_rgb_texture.png': 'ee26edc2818d59c889f1acd0efae2e7f7f16925573f973209c2a345a84cca1fd',
}


def digest(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def demand(cond, reason):
    if not cond:
        raise ValueError(reason)


def main(p):
    demand(os.environ.get('INTEGRATED_SANDBOX') == '1', 'ORIGINAL_KERNEL_ISOLATION_REQUIRED')
    os.environ['MUJOCO_GL'] = 'disable'
    sys.path.insert(0, str(p.mujoco_path))
    import mujoco as mj
    import numpy as np
    from xml.etree import ElementTree as ET
    demand(mj.__version__ == '3.2.3', 'WRONG_MUJOCO_VERSION')
    demand(digest(p.model) == MODEL_SHA and digest(p.state) == SNAP_SHA, 'FROZEN_HASH_MISMATCH')
    sources = {}
    for filename, h in ASSET_SHA.items():
        f = p.model.parent / ('assets' if filename.endswith('.STL') else '.') / filename
        demand(digest(f) == h, 'FROZEN_ASSET_CHANGED:' + filename)
        sources[filename] = dict(path=str(f), sha256=h)
    snap = json.loads(p.state.read_text())
    demand(snap['model_sha256'] == MODEL_SHA and snap['source_run_id'] == BASELINE
           and snap['source_step'] == 128 and snap['source_simulated_seconds'] == .25600000000000017
           and snap['passed'], 'SOURCE_MISMATCH')
    m = mj.MjModel.from_xml_path(str(p.model))
    d = mj.MjData(m)
    demand((m.nq,m.nv,m.nu,m.nmocap,m.opt.timestep) == (15,14,8,1,.002), 'MODEL_STRUCTURE_MISMATCH')
    archived_ctrl_not_written = d.ctrl.copy()
    qpos = np.asarray(snap['qpos'], dtype=np.float64)
    demand(qpos.shape == d.qpos.shape and np.isfinite(qpos).all(), 'INVALID_QPOS')
    # Extract only archived mocap slots, without installing the ctrl vector.
    full = np.asarray(snap['state'], dtype=np.float64)
    integration = mj.mjtState.mjSTATE_INTEGRATION
    indices = {}
    off = 0
    for flag in ('TIME','QPOS','QVEL','ACT','WARMSTART','CTRL','QFRC_APPLIED','XFRC_APPLIED',
                 'EQ_ACTIVE','MOCAP_POS','MOCAP_QUAT','USERDATA','PLUGIN'):
        spec = getattr(mj.mjtState, 'mjSTATE_' + flag)
        size = mj.mj_stateSize(m,spec)
        indices[flag] = (off, off + size)
        off += size
    demand(off == mj.mj_stateSize(m,integration) == full.size and int(integration) == snap['state_spec'],
           'WRONG_INTEGRATION_VECTOR')
    def segment(name):
        a,b=indices[name]
        return full[a:b]
    demand(segment('QPOS').tobytes() == qpos.tobytes()
           and segment('TIME').tolist() == [snap['source_simulated_seconds']], 'SOURCE_STATE_QPOS_OR_TIME_MISMATCH')
    d.time = snap['source_simulated_seconds']
    d.qpos[:] = qpos
    d.mocap_pos[:] = segment('MOCAP_POS').reshape(d.mocap_pos.shape)
    d.mocap_quat[:] = segment('MOCAP_QUAT').reshape(d.mocap_quat.shape)
    mj.mj_kinematics(m,d)
    demand(d.qpos.tobytes() == qpos.tobytes() and d.time == snap['source_simulated_seconds']
           and d.ctrl.tobytes() == archived_ctrl_not_written.tobytes(), 'DYNAMICS_MUTATION')
    def tf(pos,rot):
        t=np.eye(4)
        t[:3,3]=pos
        t[:3,:3]=np.asarray(rot).reshape(3,3)
        return t
    def q_to_R(q):
        a=np.empty(9)
        mj.mju_quat2Mat(a,np.asarray(q,dtype=np.float64))
        return a.reshape((3,3))
    def id(kind,name):
        i=mj.mj_name2id(m,getattr(mj.mjtObj,'mjOBJ_'+kind),name)
        demand(i>=0,'MISSING_'+kind+':'+name)
        return i
    def name(kind,i):
        return mj.mj_id2name(m,getattr(mj.mjtObj,'mjOBJ_'+kind),i)
    def list_tf(a):
        return a.ravel().tolist()
    def vec(node,key,default):
        return np.asarray([float(x) for x in node.get(key,default).split()])
    B = {name('BODY',b):b for b in range(m.nbody)}
    L = {'base_link': np.eye(4)}
    for n in BODY_NAMES:
        L[n] = tf(d.xpos[B[n]],d.xmat[B[n]])
    modelxml = ET.parse(p.model).getroot()
    mesh_entries = {e.get('name'):e for e in modelxml.findall('asset/mesh')}
    native_owner = {'world':'base_link'}
    robot_collision = {}
    for i in range(m.ngeom):
        if not (m.geom_contype[i] or m.geom_conaffinity[i]) or m.geom_type[i] != mj.mjtGeom.mjGEOM_MESH:
            continue
        b = int(m.geom_bodyid[i]); dep = int(m.geom_dataid[i]); mesh = name('MESH',dep)
        body = name('BODY',b)
        owner = 'Grasp_base' if mesh=='Grasp_base' else native_owner.get(body,body)
        xf = tf(d.geom_xpos[i],d.geom_xmat[i])
        mesh_t = tf(m.mesh_pos[dep],q_to_R(m.mesh_quat[dep]))
        # Compiled mesh local coordinates removed center/orientation. Invert
        # that compile-time transform for comparing original STL frames.
        origin = xf @ np.linalg.inv(mesh_t)
        element = mesh_entries[mesh]
        robot_collision[owner] = dict(geom_id=i, geom_index_owner=body, active_collision=True,
            mesh_name=mesh, raw_mesh=sources[element.get('file')],
            scale=vec(element,'scale','1 1 1').tolist(),
            contype=int(m.geom_contype[i]),conaffinity=int(m.geom_conaffinity[i]),
            compiled_geom_transform=list_tf(xf),compiled_mesh_center_transform=list_tf(mesh_t),
            raw_mesh_world_transform=list_tf(origin),
            raw_body_world_transform=list_tf(tf(d.xpos[b],d.xmat[b])))
    demand(set(robot_collision)=={'base_link','Grasp_base',*BODY_NAMES},'UNEXPECTED_ACTIVE_ROBOT_COLLISION_SET')
    L['Grasp_base']=L['Link6']  # observed native fixed child, identity transform
    joints={}
    for n in CONTROLS:
        j=id('JOINT',n)
        adr=int(m.jnt_qposadr[j])
        joints[n]=dict(joint_id=j, qpos_address=adr, qpos=float(d.qpos[adr]),
            body=name('BODY',int(m.jnt_bodyid[j])), axis_body=m.jnt_axis[j].tolist(),
            axis_world=d.xaxis[j].tolist(), position_bounds=m.jnt_range[j].tolist())
    target={}
    for n in ('target_obb','carton_work_support_geom','fixed_base_mount_geom'):
        i=id('GEOM',n)
        target[n]=dict(geom_id=i,world_transform=list_tf(tf(d.geom_xpos[i],d.geom_xmat[i])),
                       size_m=(2*m.geom_size[i]).tolist())
    result=dict(schema=1,status='SEALED_MUJOCO_KINEMATICS_PASS',mujoco_version=mj.__version__,
        operation='kinematics_only',physics_steps=0,actuator_target_writes=0,data_ctrl_writes=0,
        contact_solve_calls=0,mj_forward_calls=0,hardware_connections=0,
        source_run_id=BASELINE,source_step=snap['source_step'],simulation_time=d.time,
        model=dict(path=str(p.model),sha256=MODEL_SHA),snapshot=dict(path=str(p.state),sha256=SNAP_SHA),
        exact_qpos_preserved=True,fresh_ctrl_unchanged=True,ctrl_is_fresh_default_not_historical=True,
        qpos=d.qpos.tolist(),joints=joints,
        link_world_transforms={k:list_tf(v) for k,v in L.items()},robot_collision=robot_collision,
        world_geoms=target)
    output=p.output
    if output is None:
        output=Path(os.environ['SIMULATION_VALIDATION_OUTPUT'])/'mujoco_kinematics.json'
    with output.open('x',encoding='utf-8') as f:
        f.write(json.dumps(result,ensure_ascii=False,indent=2,allow_nan=False)+'\n')


if __name__ == '__main__':
    cli=argparse.ArgumentParser()
    cli.add_argument('--model',type=Path,required=True)
    cli.add_argument('--state',type=Path,required=True)
    cli.add_argument('--mujoco-path',type=Path,required=True)
    cli.add_argument('--output',type=Path)
    main(cli.parse_args())
