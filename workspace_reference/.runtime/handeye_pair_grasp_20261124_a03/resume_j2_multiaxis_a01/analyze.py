"""Only disk reads and local geometric diagnostics. No ROS or device calls."""
from pathlib import Path
import hashlib
import json
import sys
import socket
import numpy as np
from scipy.spatial.transform import Rotation

def block(event, args):
    if event in ('socket.connect', 'socket.bind', 'socket.sendto'):
        raise RuntimeError('offline board route')
sys.addaudithook(block)
from alicia_flexible_grasp.robot.observation_path_guard import SerialUrdfFk
from alicia_flexible_grasp.grasp.gripper_geometry import GripperGeometry, _box_corners, _stage_boxes

here = Path(__file__).resolve().parent
parent = here.parent
root = parent.parent.parent
wt = root/'.worktrees/protocol-v3-upgrade'
models = wt/'.runtime/candidate_models/current_assembly_20261124_a01'
archive = Path('/home/zhuyupei/ssd_data/实验记录/Robot-Controller/maintenance/gen36_fault_pose_fixed_board_20261124_shift_continue_a01/board_observations.json')
board = json.loads(archive.read_bytes())
sha = lambda data: hashlib.sha256(data).hexdigest()
model = models/'current_assembly_effective78.urdf'
eye = board['handeye']
manifest = json.loads((models/'pair_manifest.json').read_bytes())['pair_identity']
assert sha(model.read_bytes()) == manifest['model_sha256'] == board['model_sha256']
assert sha(Path(eye['calibration_file']).read_bytes()) == manifest['handeye_sha256']
fk = SerialUrdfFk(model.read_text(), [f'Joint{i}' for i in range(1,7)])
mount = np.eye(4)
mount[:3,:3] = Rotation.from_quat(eye['rotation_xyzw']).as_dcm()
mount[:3,3] = eye['translation_xyz']
optical = np.eye(4)
optical[:3,:3] = [[0,0,1],[-1,0,0],[0,-1,0]]
X = mount @ optical
cam = board['camera_runtime_profile']['geometry_intrinsics']
assert cam['model'] == 'none' and not any(cam['coeffs'])
geometry_file=archive.parent.parent/'gen36_fault_pose_board_shift_route_20261124_resume_j2_a01/center_J2_post_hold_geometry.json'
g=json.loads(geometry_file.read_bytes())
assert np.allclose(mount,g['T_tool_camera'],rtol=0,atol=1e-12)
assert g['camera_parameters']['runtime_profile']['geometry_intrinsics']==cam
assert sha((geometry_file.parent/'robot_description.urdf').read_bytes())==manifest['model_sha256']
br = np.array([g['T_base_board']])
assert all(r['quality']['pose_ok'] and r['stationary'] for r in board['rows'])
board_corners = np.array([[x,y,0] for x in (0,.18) for y in (0,.135)])
world = board_corners @ br[:,:3,:3].transpose(0,2,1) + br[:,None,:3,3]
normals = br[:,:3,2] * np.sign(br[:,2,2])[:,None]
grip = GripperGeometry(.05,.002,np.array([.0434,.0286,.06]),np.array([.1175,.155,.0774]),.003)
cad = np.concatenate([_box_corners(c,np.eye(3),dim) for w in [g["accepted_positions_rad"][6]] for _,c,dim in _stage_boxes(np.eye(4),grip,w,'y','z')])
cam_r = fk.corner_motion_radii(mount[:3,3])
cad_r = np.array([fk.corner_motion_radii(p) for p in cad])
history = json.loads((parent/'calib_coverage/coverage.json').read_bytes())['grasp_measured']
q0 = np.array(g['accepted_positions_rad'][:6])
qa = np.radians(history['initial']['q_deg'])
qb = np.radians(history['reached']['q_deg'])
waypoints = json.loads((parent/'new_board_nominal_waypoint_options.json').read_bytes())
mid_old = np.radians(waypoints['shifted_board_exact_arm_goal']['q_waypoint_deg'])

def batch_fk(q):
    assert np.all(q>=fk.limits[:,0]) and np.all(q<=fk.limits[:,1])
    F = np.broadcast_to(np.eye(4), (len(q),4,4)).copy()
    for origin,index,axis in fk.chain:
        F = F @ origin
        if index is not None:
            F[:,:3,:3] = F[:,:3,:3] @ Rotation.from_rotvec(q[:,index,None] * axis).as_dcm()
    return F

def values(q, half=None):
    F=batch_fk(q); C=F@X
    vec=world[None]-C[:,None,None,:3,3]
    P=np.einsum('sacj,sjk->sack',vec,C[:,:3,:3])
    cad_w = cad[None] @ F[:,:3,:3].transpose(0,2,1) + F[:,None,:3,3]
    clearance=np.einsum('sanj,aj->san',cad_w[:,None]-br[None,:,None,:3,3],normals)
    if half is None:
        du,dv=P[...,0]/P[...,2],P[...,1]/P[...,2]
        ul=uh=cam['fx']*du+cam['cx']; vl=vh=cam['fy']*dv+cam['cy']
        z=P[...,2]
    else:
        # The change of the inverse camera coordinates decomposes into camera
        # center translation plus rotation of the fixed center-to-corner vector.
        # Global tool-point motion radii and sum of joint angles bound both.
        rad=half@cam_r + np.linalg.norm(vec,axis=-1)*np.sum(half)
        lo=P-rad[...,None]; hi=P+rad[...,None]
        z=lo[...,2]
        assert np.all(z>0)
        def interval(axis):
            bounds=np.array([val[...,axis]/depth[...,2] for val in (lo,hi) for depth in (lo,hi)])
            return np.min(bounds,axis=0),np.max(bounds,axis=0)
        ul,uh=interval(0); vl,vh=interval(1)
        ul=cam['fx']*ul+cam['cx'];uh=cam['fx']*uh+cam['cx']
        vl=cam['fy']*vl+cam['cy'];vh=cam['fy']*vh+cam['cy']
        clearance=clearance - cad_r@half
    e=np.minimum.reduce([ul,cam['width']-1-uh,vl,cam['height']-1-vh])
    return np.column_stack([e.min(axis=(1,2)),z.min(axis=(1,2))*1000,clearance.min(axis=(1,2))*1000])

def describe(q):
    return dict(q_deg=np.degrees(q).tolist(),minimum_edge_px_depth_mm_cad_plane_mm=values(np.asarray([q]))[0].tolist())
for q in [q0,qa,mid_old,qb]:
    assert np.max(abs(batch_fk(np.array([q]))[0]-fk(q)))<1e-12
endpoints={k:describe(q) for k,q in [('actual',q0),('fault_initial',qa),('old_waypoint',mid_old),('fault_reached',qb)]}
def save(name,obj):
    with (here/name).open('w') as f:json.dump(obj,f,indent=2,allow_nan=False)
save('endpoints.json',dict(source=str(geometry_file),sha256=sha(geometry_file.read_bytes()),model=manifest,all_stored_board_poses=len(br),endpoints=endpoints))
if __name__=='__main__':print(json.dumps(endpoints))
