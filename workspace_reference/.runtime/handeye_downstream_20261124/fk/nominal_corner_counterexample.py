"""Evaluate all actual goal-error-box corners, with original FK, at the nominal best pose."""
from itertools import product
from pathlib import Path
import ast
import json
import hashlib
import numpy as np
from search_with_arrival import HERE, fk, kw, reserve, source
from alicia_grasp_modes.observe_return_visual import missing_side_view_gain
line = next(line for line in (HERE/'search_frozen_geometry.log').read_text().splitlines() if line.startswith('gap 5 '))
gain, q, _, _ = ast.literal_eval(line.split('best_finite_plane_m ')[-1])
q=np.asarray(q)
audit_path=next(Path('/home/zhuyupei/ssd_data/实验记录/Robot-Controller/maintenance').glob('handeye_pair_grasp_20261124T062039*/observation_request_208_audit.json'))
original=json.loads(audit_path.read_text())
geometry=original['replay_geometry']
evidence=original['observation_failure_diagnostics']['source']['captured_audit']
corners208=np.array(geometry['obb_center_base_m'])+(np.array(list(product((-.5,.5),repeat=3)))*np.array(geometry['obb_size_xyz_m']))@np.array(geometry['R_base_obb']).T
assert hashlib.sha256(corners208.tobytes()).hexdigest()==evidence['conservative_target_corners_sha256']
prism=source['arrival_projection']['prism_base']
assert hashlib.sha256(prism.tobytes()).hexdigest()==evidence['arrival_projection']['prism_sha256']
points=np.vstack((corners208,prism))
camera=reserve.camera
def sample(q):
    transform=fk(q) @ source['tool_from_camera']
    p=(points-transform[:3,3])@transform[:3,:3]
    uv=np.array([camera['cx'],camera['cy']])-p[:,1:]*np.array([camera['fx'],camera['fy']])/p[:,:1]
    margins = np.c_[uv[:,0],camera['width']-1-uv[:,0],uv[:,1],camera['height']-1-uv[:,1]]
    point,edge=np.unravel_index(np.argmin(margins),margins.shape)
    return dict(q=q.tolist(), margin_px=float(margins[point,edge]),point_index=int(point),
                edge=('left','right','top','bottom')[edge], required_margin_px=24,
                point_uv=uv[point].tolist(),depth_m=float(p[point,0]),
                all_depth_in_range=bool(np.min(p[:,0])>=.07 and np.max(p[:,0])<=.5))
nom=sample(q)
corners=[]
for signs in product((-1,1),repeat=len(q)):
    corners.append(sample(q+np.asarray(kw['endpoint_error_bounds_rad'])*signs))
result=dict(input='request208 exact hash-verified OBB and shared source reference prism',
    nominal=nom,best_nominal_projected_side_m=gain, corners=len(corners),
    violated=sum(c['margin_px']<24 for c in corners), worst=min(corners,key=lambda c:c['margin_px']),
    audit_path=str(audit_path), signs_order='six joint angles original order, each sign +/- endpoint tolerance')
(HERE/'nominal_corner_counterexample.json').write_text(json.dumps(result,indent=2))
print('nominal',nom['margin_px'],'worst',result['worst']['margin_px'],'failures',result['violated'])
