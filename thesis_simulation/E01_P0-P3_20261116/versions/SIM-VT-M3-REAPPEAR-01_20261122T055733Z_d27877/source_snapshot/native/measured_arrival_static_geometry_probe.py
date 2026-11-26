"""Use frozen carton model and assert a zero-integration geometry probe."""
from pathlib import Path
import json
from sys import argv
import hashlib

import mujoco as mj
import numpy as np

root = Path(argv[1])
base = root.parent
model_path = root/'models/frozen_scene/model.xml'
jaw = base/'SIM-E03-B-VT-01-JAW-GEOM_20261119T070250Z_a1ac89'/'pad_subpatch_correspondence.json'
past = base/'SIM-E02-B_20261118T082354Z_1ba6ab'/'datasets/SIM_E02_B/physics_truth/view_contact_01'
source = json.loads((root/'evidence/observed_start.json').read_bytes())
record = json.loads((past/'trial_config.json').read_bytes())
mapping = json.loads(jaw.read_bytes())
m = mj.MjModel.from_xml_path(str(model_path))
d = mj.MjData(m)
state = np.asarray(source['state'], float)
mj.mj_setState(m, d, state, mj.mjtState.mjSTATE_INTEGRATION)
mj.mj_forward(m,d)
geom,body = mj.mjtObj.mjOBJ_GEOM,mj.mjtObj.mjOBJ_BODY

def gid(name):
    return mj.mj_name2id(m, geom, name)

def bid(name):
    return mj.mj_name2id(m, body, name)

target,table,mount = map(gid,('target_obb','carton_work_support_geom','fixed_base_mount_geom'))
fingers = [next(g for g in range(m.ngeom) if m.geom_bodyid[g]==bid(b) and m.geom_contype[g] and m.geom_conaffinity[g])
           for b in ('Link7','Link8')]
qstart = d.qpos.copy()

def world_pose():
    return d.xpos[bid('Link6')].copy(), d.xmat[bid('Link6')].reshape(3,3).copy()

def restore(arm, gap=.05):
    d.qpos[:] = qstart
    d.qvel[:] = 0.
    d.qpos[:6] = arm
    d.qpos[6:8] = [-gap*.5, gap*.5]
    d.ctrl[:] = d.qpos[:8]
    mj.mj_forward(m,d)

def contacts():
    examples=[]
    for i in range(d.ncon):
        c=d.contact[i]
        if any(g in c.geom for g in fingers) and target in c.geom:
            f=next(g for g in fingers if g in c.geom)
            fi=int(m.geom_bodyid[f])
            n=np.array(c.frame[:3])*(1 if c.geom1==f else -1)
            R=d.xmat[fi].reshape(3,3)
            midpoint_body=(c.pos-d.xpos[fi])@R
            finger_point_body=(c.pos-.5*c.dist*n-d.xpos[fi])@R
            force=np.empty(6);mj.mj_contactForce(m,d,i,force)
            examples.append(dict(geom_pair=list(map(int,c.geom)),finger='left' if f==fingers[0] else 'right',
                              midpoint_body=midpoint_body.tolist(),finger_point_body=finger_point_body.tolist(),
                              normal_body=(n@R).tolist(),dist_m=float(c.dist),force_n=float(force[0]),
                              efc_address=int(c.efc_address)))
    return examples

def pose_read(arm):
    restore(arm)
    pa=palm_result()
    xx=[]
    for f in fingers:
        for g in (target,table):
            segment=np.empty(6)
            distance=mj.mj_geomDistance(m,d,f,g,1.,segment)
            xx.append(dict(finger_geom=f,other_geom=g,distance_m=distance,endpoints_world=segment.tolist()))
    captures=[]
    for opening in np.arange(.05,.01955,-.00005):
        restore(arm, opening)
        contain=contacts()
        all_other=set()
        for c in d.contact:
            if set(c.geom) not in (set([target,table]),set([target,fingers[0]]),set([target,fingers[1]])):
                all_other.add(tuple(sorted(map(int,c.geom))))
        if contain or all_other:
            captures.append(dict(gap_coordinate_m=float(opening),finger_target_contacts=contain,
                                 other_geom_pairs=sorted(all_other)))
            if len(captures)>=21: break
    return dict(arm=list(arm),palm=pa,open_geom_clearance=xx,first_contacts=captures)

def palm_result():
    pos,rot=world_pose()
    return dict(world_position=pos.tolist(),rotation=rot.tolist())

historic_actual = next(json.loads(line)['qpos'][:6] for i,line in enumerate(
    (past/'steps.jsonl').open()) if i==4645)
q=np.array(record['approach_arm_grasp_rad'])
restore(q)
pos,rot=world_pose()
dz=float(qstart[10]-record.get('object_initial_xyz_m',[0,0,.00625])[2])
# Geometric candidate provenance only; exact original q solves verified by native plan.
for _ in range(7):
    restore(q)
    pp,_=world_pose()
    j=np.zeros((3,m.nv));jr=np.zeros((3,m.nv))
    mj.mj_jacBody(m,d,j,jr,bid('Link6'))
    v=np.r_[pos+[0,0,dz]-pp,np.zeros(3)]
    q+=np.linalg.solve(np.r_[j[:,:6],jr[:,:6]],v)
results=dict(model_sha256=hashlib.sha256(model_path.read_bytes()).hexdigest(),
             pad_sha256=hashlib.sha256(jaw.read_bytes()).hexdigest(),
             time_s=float(d.time),mj_steps=0,source_steps=source['source_step'],
             carton_free_qpos=qstart[8:15].tolist(),
             identities=dict(target=target,table=table,mount=mount,fingers=fingers,
                 gripper_solimp=[m.geom_solimp[g].tolist() for g in (target,*fingers)],
                 gripper_force_range=m.actuator_forcerange[-2:].tolist()),
             cases={k:pose_read(arm) for k,arm in (
                 ('archived_high',record['approach_arm_high_rad']),
                 ('archived_grasp',record['approach_arm_grasp_rad']),
                 ('archived_measured_arm_4645',historic_actual),
                 ('archived_grasp_corrected_for_settled_carton_z',q.tolist()))})
print(json.dumps(results,indent=2))
