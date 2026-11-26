"""Offline board projection and nominal endpoint alternatives, without ROS."""
import hashlib
import json
from pathlib import Path
import socket
import sys

import numpy as np
from scipy.optimize import minimize
from tf.transformations import quaternion_matrix
from alicia_flexible_grasp.robot.observation_path_guard import SerialUrdfFk


def prohibit(*args, **kwargs):
    raise AssertionError('offline projection forbids network')


socket.socket.connect = prohibit
socket.socket.connect_ex = prohibit
station, previous, output = (Path(p) for p in sys.argv[1:])
board = json.loads((station/'board_observations.json').read_text())
pose_rows = json.loads(previous.read_text())['rows']
xml = Path('.runtime/candidate_models/current_assembly_20261124_a01/current_assembly_effective78.urdf').read_text()
assert hashlib.sha256(xml.encode()).hexdigest() == board['model_sha256']
fk = SerialUrdfFk(xml, tuple(f'Joint{i}' for i in range(1,7)))
cam = board['camera_runtime_profile']['geometry_intrinsics']
assert cam['model']=='none'
eye = board['handeye']
mount = quaternion_matrix(eye['rotation_xyzw'])
mount[:3,3] = eye['translation_xyz']
optical = np.eye(4)
optical[:3,:3] = [[0,0,1],[-1,0,0],[0,-1,0]]
board_transform = np.array(board['rows'][len(board['rows'])//2]['T_base_board'])
corners = np.array([[x,y,0.,1.] for x in (0.,.18) for y in (0.,.135)])
world = corners @ board_transform.T
q0 = np.array(board['last_joint_positions_rad'])
qa, qb = (np.median([r['joints_rad'] for r in pose_rows if r['view']==p],axis=0)
          for p in ('initial','reached'))


def evaluate(q, points=world):
    T = fk(q) @ mount @ optical
    P = points @ np.linalg.inv(T).T
    u = cam['fx'] * P[:,0]/P[:,2] + cam['cx']
    v = cam['fy'] * P[:,1]/P[:,2] + cam['cy']
    edges = np.r_[u,v,cam['width']-1-u,cam['height']-1-v]
    return edges,P[:,2],np.column_stack((u,v))


def metrics(q, points=world):
    e,z,uv = evaluate(q,points)
    return dict(q_deg=np.degrees(q).tolist(),minimum_edge_px=float(e.min()),
                minimum_depth_m=float(z.min()),corners_px=uv.tolist())


results = {}
for names in ((5,), (0,5), (0,3,5)):
    # Keep the elbow and wrist pitch at the fault angles in all alternatives.
    ids = np.array(names)
    def q(d):
        values = qb.copy()
        values[ids] += d
        return np.clip(values, fk.limits[:,0], fk.limits[:,1])
    def constraint(d):
        e,z,_ = evaluate(q(d))
        return np.r_[(e-32.)/100.,(z-.132)*10.]
    bounds = [(max(-.7, fk.limits[i][0]-qb[i]), min(.7, fk.limits[i][1]-qb[i])) for i in ids]
    trials = [minimize(lambda d: d@d, seed, method='SLSQP', bounds=bounds,
                       constraints=[{'type':'ineq','fun':constraint}],
                       options={'maxiter':120,'ftol':1e-9})
              for seed in (np.zeros(len(ids)),np.full(len(ids),.1),np.full(len(ids),-.1))]
    feasible = [r for r in trials if r.success and min(constraint(r.x))>=-1e-6]
    if feasible:
        d = min(feasible,key=lambda r:r.fun).x
        candidate = q(d)
        line = [metrics(q0 + s*(candidate-q0)) for s in np.linspace(0,1,101)]
        results[str(tuple(i+1 for i in names))] = dict(**metrics(candidate),
            delta_deg=np.degrees(candidate-qb).tolist(),
            nominal_line_minimum_edge_px=min(r['minimum_edge_px'] for r in line),
            nominal_line_minimum_depth_m=min(r['minimum_depth_m'] for r in line))
    else:
        results[str(tuple(i+1 for i in names))] = None


def shifted(d):
    p = world.copy()
    p[:,:3] += board_transform[:3,:2] @ d
    return p


nominal_route = [first + s*(last-first) for first,last in ((q0,qa),(qa,qb))
                 for s in np.linspace(0.,1.,25)]


def constraints_for_board(d):
    return np.concatenate([np.r_[(e-35.)/100.,(z-.125)*10.]
       for Q in nominal_route for e,z,_ in [evaluate(Q,shifted(d))]])


r = minimize(lambda d:d@d,np.zeros(2),method='SLSQP',bounds=[(-.12,.12)]*2,
             constraints=[{'type':'ineq','fun':constraints_for_board}],
             options={'maxiter':120,'ftol':1e-10})
translate = (dict(board_axis_delta_mm=(1000*r.x).tolist(),
                 base_delta_mm=(1000*board_transform[:3,:2]@r.x).tolist(),
                 projections={n:metrics(q,shifted(r.x)) for n,q in [('now',q0),('initial',qa),('reached',qb)]},
                 nominal_route_min_edge_px=min(metrics(q,shifted(r.x))['minimum_edge_px'] for q in nominal_route),
                 nominal_route_min_depth_m=min(metrics(q,shifted(r.x))['minimum_depth_m'] for q in nominal_route))
             if r.success and min(constraints_for_board(r.x))>=-1e-6 else None)
report = dict(station=str(station),model_sha256=board['model_sha256'],current=metrics(q0),
    initial=metrics(qa),reached=metrics(qb),endpoint_options=results,board_translation=translate,
    scope='nominal projection only; no motion clearance or path authority')
with output.open('x') as f:
    json.dump(report,f,indent=2)
print(json.dumps(report,indent=2))
