"""ROBUST-03 source-only restoration probe, MuJoCo 3.2.3. No execution interface."""
import csv
import hashlib
import json
import os
import sys
from pathlib import Path
import numpy as np

ROOT = Path(__file__).resolve().parents[1]
VERSIONS = ROOT.parent
OBS = VERSIONS / 'SIM-VT-OBSPOSE-03_20261122T093211Z_dc1228'
REAP = VERSIONS / 'SIM-VT-M3-REAPPEAR-01_20261122T055733Z_d27877'
ROB = VERSIONS / 'SIM-VT-ROBUST-02_20261123T031125Z_069836'
OUT = ROOT / 'restored_state'

def read(path):
    return json.loads(path.read_text())

def write(name, obj):
    with (OUT/name).open('x', encoding='utf-8') as f:
        json.dump(obj, f, ensure_ascii=False, indent=2, allow_nan=False)
        f.write('\n')

def save_csv(name, rows):
    with (OUT/name).open('x', encoding='utf-8-sig', newline='') as f:
        writer = csv.DictWriter(f, fieldnames=list(rows[0]))
        writer.writeheader()
        writer.writerows(rows)

def digest(blob):
    return hashlib.sha256(blob).hexdigest()

def vhash(array):
    return digest(np.asarray(array, dtype='<f8').tobytes())

def same(a,b):
    return vhash(a) == vhash(b) and np.size(a) == np.size(b)

def checked(base, local):
    path = base/local
    checks = dict((s.split('  ',1)[1],s.split('  ',1)[0]) for s in (base/'SHA256SUMS').read_text().splitlines() if '  ' in s)
    actual = digest(path.read_bytes())
    if checks.get(local) != actual:
        raise ValueError('Source digest mismatch: ' + str(path))
    sources.append(dict(path=str(path), sha256=actual, manifest=str(base/'SHA256SUMS')))
    return path

def transform(pos, rot):
    h = np.eye(4)
    h[:3,:3], h[:3,3] = np.reshape(rot,(3,3)), pos
    return h

preflight = read(ROOT/'scene_identity'/'receipt.json')
if not preflight['p0']:
    raise RuntimeError('P0 model/fixture identity not established')
sources = []
statepath = checked(OBS,'raw/independent_settled/physically_settled_initial_state.json')
state = read(statepath)
observed = read(checked(OBS,'audit/init/independent_camera_settled/observed_start.json'))
trace = checked(OBS,'raw/independent_settled/trajectory.jsonl')
last = json.loads(trace.read_text().splitlines()[-1])
old_restore = read(checked(OBS,'raw/physics/formal_001/restore_verification.json'))
checked(OBS,'source_snapshot/obspose_worker.py')
frozen = read(checked(ROB,'configs/frozen_sources_fixed_AB.json'))
pathbind = read(checked(ROB,'continuous_certificates/final_path_binding.json'))['methods']['B']['trajectory']
assert digest(checked(ROB, 'candidate_paths/B/trajectory.npz').read_bytes()) == pathbind['sha256']
vision = read(checked(REAP,'configs/observation_vision.json'))
xml = checked(REAP,'models/frozen_scene/model.xml')
assert xml.resolve() == (OBS/'models/frozen_scene/model.xml').resolve()
assert digest(xml.read_bytes()) == observed['model_sha256'] == state['model_sha256'] == vision['model_sha256']
assert not (OUT/'recovery_receipt.json').exists(), 'Read-only result already sealed'
assert state['source_step'] == last['step'] == observed['source_step'] == 128
assert observed['fresh_state_sha256'] == digest(statepath.read_bytes())
assert observed['state_spec'] == state['state_spec'] == 8191
assert observed['physical_source_group_id'] == last['source_group_id'] == state['source_group_id']
v = np.array(state['state'], dtype='<f8')
assert same(v,observed['state']) and vhash(v) == observed['integration_f64le_sha256']
assert len(v)==146 and same(state['ctrl'],observed['ctrl']) and same(last['actuator_position_reference'],state['ctrl'])

os.environ['MUJOCO_GL']='disable'
sys.path.insert(0,vision['mujoco_path'])
import mujoco as mj
assert mj.__version__ == '3.2.3' and mj.get_mjcb_control() is None
model = mj.MjModel.from_xml_path(str(xml))
data = mj.MjData(model)
spec = int(mj.mjtState.mjSTATE_INTEGRATION)
control_bit = int(mj.mjtState.mjSTATE_CTRL)
safe_spec = spec & ~control_bit
assert safe_spec == 8159 and not(safe_spec & control_bit)
assert (model.nq,model.nv,model.nu,model.na)==(15,14,8,0) and model.nplugin == 0

def vector(bits):
    target = np.empty(mj.mj_stateSize(model, bits), dtype=np.float64)
    mj.mj_getState(model,data,target,bits)
    return target

fields = sorted((int(bit),name) for name,bit in mj.mjtState.__members__.items()
                if name.startswith('mjSTATE_') and int(bit)>0 and not(int(bit)&(int(bit)-1)))
layout = []
start = 0
for bit,name in fields:
    size = mj.mj_stateSize(model,bit)
    layout.append((name,bit,start,start+size))
    start += size
assert start == len(v)
default = vector(spec)
parts = [v[a:b] for _,bit,a,b in layout if bit != control_bit]
partial = np.concatenate(parts)
assert len(partial) == mj.mj_stateSize(model,safe_spec)==138 and np.all(data.ctrl==0)
assert not np.any(np.asarray(state['ctrl'])==0)
assert all(same(default[a:b], vector(bit)) for _,bit,a,b in layout)
assert all(same(v[a:b],state[key]) for key,bit0 in [('qpos',2),('qvel',4),('ctrl',32)]
           for _,bit,a,b in layout if bit==bit0)
# The only native state setter in this program excludes mjSTATE_CTRL.
mj.mj_setState(model,data,partial,safe_spec)
loaded = vector(spec)
assert same(vector(safe_spec),partial) and same(data.ctrl, default[44:52])
assert same(data.qpos, observed['qpos']) and same(data.qvel, observed['qvel'])
assert same(data.qpos[:8], last['robot_qpos']) and same(data.qvel[:8],last['robot_qvel'])
# Isolated forward kinematics/contact readback with the native control callback absent.
# Forward may refresh qacc_warmstart. No integration and no write to the CTRL field.
t_before = float(data.time)
mj.mj_forward(model,data)
after = vector(spec)
assert data.time == t_before == state['source_simulated_seconds']
assert same(data.ctrl, default[44:52]) and same(data.qpos, observed['qpos']) and same(data.qvel,observed['qvel'])

indices = list(range(len(v)))
bits_ref = v.view(np.uint64)
bits_restored = loaded.view(np.uint64)
bits_fwd = after.view(np.uint64)
rows,group_rows = [],[]
for name,bit,a,b in layout:
    group_rows.append(dict(field=name,bit=bit,offset=a,size=b-a,restore_requested=bool(bit & safe_spec),
                       before_forward_mismatches=int(np.sum(bits_ref[a:b]!=bits_restored[a:b])),
                       after_forward_mismatches=int(np.sum(bits_ref[a:b]!=bits_fwd[a:b]))))
    for i in indices[a:b]:
        rows.append(dict(index=i,field=name,index_in_field=i-a,sealed=v[i],fresh=default[i],
                         masked_import=loaded[i],after_forward=after[i],
                         import_exact=bool(bits_ref[i]==bits_restored[i]),
                         after_forward_exact=bool(bits_ref[i]==bits_fwd[i])))
save_csv('state_components.csv', rows)
save_csv('state_layout.csv', group_rows)
write('reference_chain.json',sources)

cam = model.camera('unknown_rgbd').id
assert model.body(int(model.cam_bodyid[cam])).name=='Link6'
local_R = np.empty(9)
mj.mju_quat2Mat(local_R,model.cam_quat[cam])
parent_to_camera = transform(model.cam_pos[cam],local_R)
hist_cam=transform(observed['camera_world_pos_m'],observed['camera_world_rotation_3x3'])
cam_pose=transform(data.cam_xpos[cam], data.cam_xmat[cam])
tooloffset=np.asarray(frozen['poses']['A']['Link6_T_tool0'])
live_L6=transform(data.body('Link6').xpos,data.body('Link6').xmat)
tool = live_L6@tooloffset
tool_history = hist_cam@np.linalg.inv(parent_to_camera)@tooloffset
scene_rows=[]
for obj in observed['world_objects']:
    geomname={'diagnostic_target':'target_obb','observed_support':'fixed_base_mount_geom',
              'carton_work_support':'carton_work_support_geom'}[obj['id']]
    g=data.geom(geomname)
    current=transform(g.xpos,g.xmat)
    hist=np.array(obj['transform']).reshape(4,4)
    scene_rows.append(dict(native_object=obj['id'],mujoco_geom=geomname,
                      geom_id=int(g.id),body_id=int(model.geom_bodyid[g.id]),world_T_after=current.tolist(),
                      world_T_sealed=hist.tolist(),max_abs_translation_m=float(max(abs(current[:3,3]-hist[:3,3]))),
                      max_abs_rotation_entry=float(np.max(abs(current[:3,:3]-hist[:3,:3])))))
write('source_kinematics.json',dict(frame='MuJoCo world; rotations world from local',length_unit='m',
        source_camera=hist_cam.tolist(),current_camera=cam_pose.tolist(),camera_position_exact=same(data.cam_xpos[cam],observed['camera_world_pos_m']),
        camera_rotation_exact=same(data.cam_xmat[cam],observed['camera_world_rotation_3x3']),
        source_tool_derived_from_sealed_camera_and_fixed_install=tool_history.tolist(),
        current_world_T_link6=live_L6.tolist(),current_world_T_tool0=tool.tolist(),
        tool_max_abs_entry_diff=float(np.max(abs(tool-tool_history))),
        tool0_provenance='ROBUST-02 configs/frozen_sources_fixed_AB.json poses.A.Link6_T_tool0',
        current_carton_qpos=data.qpos[8:].tolist(),carton_qpos_exact=same(data.qpos[8:],observed['carton_free_qpos']),
        world_objects=scene_rows,base_world_pose=transform(data.xpos[0],data.xmat[0]).tolist(),
        base_binding='MuJoCo fixed base collision geometry welded to world; original URDF base_link',
        after_forward_used_default_ctrl=True))

contacts=[]
for i in range(data.ncon):
    c=data.contact[i]
    g1,g2=int(c.geom1),int(c.geom2)
    force=np.empty(6)
    mj.mj_contactForce(model,data,i,force)
    contacts.append(dict(geom1=g1,geom2=g2,geom_names=[model.geom(g1).name,model.geom(g2).name],
        bodies=[model.body(int(model.geom_bodyid[g1])).name,model.body(int(model.geom_bodyid[g2])).name],
        signed_dist_m=float(c.dist),position_m=c.pos.tolist(),normal_world_geom1_to_geom2=c.frame[:3].tolist(),
        efc_address=int(c.efc_address),diagnostic_only_normal_force_n=float(force[0])))
pairs=lambda xx: sorted(tuple(sorted((x['geom1'],x['geom2']))) for x in xx)
write('contact_comparison.json',dict(historical_source_step=last['step'],historical_all=last['all_pairs'],
       current=contacts,contact_pair_multiset_equal=pairs(last['all_pairs'])==pairs(contacts),
       current_contact_count=len(contacts),historical_count=len(last['all_pairs']),
       scope='Source-only forward at zero controls. Constraint force is diagnostic and cannot certify the full historical dynamic state.'))
np.savez(OUT/'vectors.npz',source=v,fresh=default,masked_import=loaded,after_forward=after)
write('recovery_receipt.json',dict(
   result='BLOCKED_FULL_STATE_CTRL_WRITE_REQUIRED',model_sha256=state['model_sha256'],
   state_spec=spec,imported_spec=safe_spec,forbidden_spec_bit=control_bit,shape=[model.nq,model.nv,model.nu,model.na],
   source_group=state['source_group_id'],initialization_group=observed['initialization_group_id'],
   step=last['step'],source_time_s=t_before,time_after_forward_s=float(data.time),
   sealed_integration_sha256=vhash(v),imported_integration_sha256=vhash(loaded),
   after_forward_integration_sha256=vhash(after),source_ctrl=state['ctrl'],initial_native_ctrl=default[44:52].tolist(),
   ctrl_after_forward=data.ctrl.tolist(),imported_fields_count=len(partial),
   import_mismatch_indices=np.flatnonzero(bits_ref!=bits_restored).tolist(),
   forward_mismatch_indices=np.flatnonzero(bits_ref!=bits_fwd).tolist(),
   qpos15_exact=True,qvel14_exact=True,act_count=model.na,
   native_position_servo_inputs_count=model.nu,sealed_restore_receipt=old_restore,
   historical_marker='historical receipt used full mj_setState before any NEW motion setpoint; that writes native CTRL',
   support_pair_multiset_exact=pairs(last['all_pairs'])==pairs(contacts),
   calls={'MjData':1,'masked_mj_setState':1,'mj_forward':1,'mj_step':0,'ctrl_write':0,'dispatch':0,
          'formal_motion':0,'rgbd_exposure':0,'render':0,'yolo':0,'tactile':0,'hardware':0},
   warning_count=sum(int(w.number) for w in data.warning),
   stop='Source-state mismatch; downstream live A/midpoint/B/transition pose queries suppressed.'))
