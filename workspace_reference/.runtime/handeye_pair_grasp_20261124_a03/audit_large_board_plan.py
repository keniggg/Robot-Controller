"""Offline audit of the unexecuted MoveIt trajectory against the measured board."""
import hashlib
import itertools
import json
import math
from pathlib import Path
import sys
from types import SimpleNamespace

import numpy as np
from scipy.spatial.transform import Rotation
from alicia_flexible_grasp.grasp.gripper_geometry import GripperGeometry, _box_corners, _stage_boxes
from alicia_flexible_grasp.robot.observation_path_guard import (
    SerialUrdfFk, _derivative_bound, segment_coefficients,
)


plan_path, board_path, output = (Path(p) for p in sys.argv[1:])
plan = json.loads(plan_path.read_text())
board = json.loads(board_path.read_text())
record, = plan['queries']
assert record['code']==1
assert hashlib.sha256((plan_path.parent/(record['label']+'.rosmsg')).read_bytes()).hexdigest()==record['trajectory_sha256']
xml = (board_path.parent/'robot_description.urdf').read_text()
assert hashlib.sha256(xml.encode()).hexdigest()==plan['active_model_sha256']
fk = SerialUrdfFk(xml, record['joint_names'])
mount = np.array(board['T_tool_camera'])
opt = np.eye(4)
opt[:3,:3] = [[0,0,1],[-1,0,0],[0,-1,0]]
plane = np.asarray(board['T_base_board'])
normal = plane[:3,2] * np.sign(plane[2,2])
world_board = np.array([[x,y,0.] for x in (0,.18) for y in (0,.135)]) @ plane[:3,:3].T + plane[:3,3]
cam = board['camera_parameters']['runtime_profile']['geometry_intrinsics']
assert cam['model']=='none'
grip = GripperGeometry(.05,.002,np.array([.0434,.0286,.06]),np.array([.1175,.155,.0774]),.003)
opening = board['accepted_positions_rad'][6]
corners = np.concatenate([_box_corners(c,np.eye(3),s) for _,c,s
                          in _stage_boxes(np.eye(4),grip,opening,'y','z')])
radius = np.array([fk.corner_motion_radii(p) for p in corners])


def metrics(q):
    body = np.broadcast_to(np.eye(4), (len(q),4,4)).copy()
    for fixed,index,axis in fk.chain:
        body = body @ fixed
        if index is not None:
            body[:,:3,:3] = body[:,:3,:3] @ Rotation.from_rotvec(q[:,index,None]*axis).as_dcm()
    camera = body @ mount @ opt
    points = (world_board - camera[:,None,:3,3]) @ camera[:,:3,:3]
    z = points[:,:,2]
    with np.errstate(divide='ignore',invalid='ignore'):
        u = cam['fx']*points[:,:,0]/z + cam['cx']
        v = cam['fy']*points[:,:,1]/z + cam['cy']
    edge = np.minimum.reduce([u,cam['width']-1-u,v,cam['height']-1-v])
    height = (corners @ body[:,:3,:3].transpose(0,2,1) + body[:,None,:3,3] - plane[:3,3]) @ normal
    return edge.min(axis=1), z.min(axis=1), height.min(axis=1)


points = [SimpleNamespace(**row) for row in record['points']]
lower = float('inf')
samples, times = [], []
for a,b in zip(points,points[1:]):
    duration = (b.t_ns-a.t_ns)*1e-9
    polynomial = segment_coefficients(a,b,duration,6)
    derivative = _derivative_bound(polynomial,0.,1.)
    count = max(1,int(math.ceil(np.degrees(sum(derivative))/.05)))
    fractions = (np.arange(count)+.5)/count
    q = fractions[:,None]**np.arange(6) @ polynomial.T
    # The derivative in each axis bounds the position variation on either
    # side of the interval centre. The largest CAD corner radius then gives
    # an outward bound for projection onto the physical plane.
    half = derivative/(2*count)
    clr = metrics(q)[2]
    lower = min(lower,float(clr.min() - np.max(radius@half))-1e-10)
    samples.append(q)
    times.extend((a.t_ns*1e-9+duration*fractions).tolist())
samples = np.vstack(samples)
edge,z,clearance = metrics(samples)

# Use the same full-band allowance used by the formal observation planner.
# A single admissible clearance counterexample defeats a universal claim.
band = .12 + math.pi/4096
offsets = np.array(list(itertools.product((-band,0.,band), repeat=6)))
witness = None
for k in np.unique(np.r_[0,len(samples)-1,np.argsort(clearance)[:16],np.linspace(0,len(samples)-1,65).astype(int)]):
    q = np.clip(samples[k]+offsets, fk.limits[:,0],fk.limits[:,1])
    values = metrics(q)[2]
    i = int(values.argmin())
    if values[i] < .020 and (witness is None or values[i] < witness['clearance_m']):
        witness = dict(t_sec=times[k],clearance_m=float(values[i]),q_deg=np.degrees(q[i]).tolist(),
                       nominal_q_deg=np.degrees(samples[k]).tolist())
report = dict(trajectory_sha256=record['trajectory_sha256'],
    source_path=str(plan_path),geometry_source=str(board_path), nominal_final_time_sec=points[-1].t_ns*1e-9,
    planned_waypoints=len(points), continuous_clearance_lower_bound_m=lower,
    sampled_states=len(samples),minimum_sampled_clearance_m=float(clearance.min()),
    minimum_sampled_edge_px=float(edge.min()),minimum_sampled_depth_m=float(z.min()),
    formal_model_tracking_radius_rad=band,formal_tracking_counterexample=witness,
    scope='Offline nominal spline excluding controller bridge, plus mathematical tracking-band counterexample. No commands.')
with output.open('x') as f:
    json.dump(report,f,indent=2,allow_nan=False)
print(json.dumps(report,indent=2))
