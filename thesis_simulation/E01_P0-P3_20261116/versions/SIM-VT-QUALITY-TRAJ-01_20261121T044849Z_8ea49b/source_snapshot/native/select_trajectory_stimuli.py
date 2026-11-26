"""Commit one geometry-only endpoint per predeclared family from finite FK."""
import argparse
import csv
from itertools import product
import json
import math
import os
from pathlib import Path
import sys

from pilot01_readonly import Preview, REUSE, need, sha, write


def projection(camera, q):
    np = camera.np
    pos, rot = camera.pose(q)
    optical = np.column_stack((rot[:, 0], -rot[:, 1], -rot[:, 2]))
    camera_corners = (camera.corners-pos) @ optical
    depth = camera_corners[:, 2]
    fx,fy,cx,cy,width,height = camera.k
    pixels = camera_corners[:, :2] / depth[:, None] * [fx, fy] + [cx, cy]
    lower, upper = pixels.min(axis=0),pixels.max(axis=0)
    center = (camera.target_center-pos) @ optical
    center_px = (center[:2] / center[2]) * [fx, fy] + [cx, cy]
    near, far = camera.camera_range
    axial_ok = near < depth.min() and depth.max() < far
    center_ok = 0 <= center_px[0] < width and 0 <= center_px[1] < height
    max_toward = (np.linalg.norm(camera.target_center-camera.start_pos)
                  - np.linalg.norm(camera.target_center-pos))
    clipped = axial_ok and (lower[0] < 0 or lower[1] < 0 or upper[0] > width-1 or upper[1] > height-1)
    return dict(projected_box_uvuv=[float(lower[0]),float(lower[1]),float(upper[0]),float(upper[1])],
                center_px=center_px.tolist(),range_ok=bool(axial_ok),center_in_image=bool(center_ok),
                radial_toward_m=float(max_toward),frustum_clips_box=bool(clipped),
                camera_world_pos_m=pos.tolist(),camera_world_rotation=rot.tolist())


def inside_joint_range(camera, q):
    np = camera.np
    indexes = [camera.mj.mj_name2id(camera.model, camera.mj.mjtObj.mjOBJ_JOINT,f'Joint{i}') for i in range(1,7)]
    native = camera.model.jnt_range[indexes,:]
    return bool(np.all(native[:,0] <= q) and np.all(q <= native[:,1]))


def select(root, protocol, out):
    import numpy as np
    p=json.loads(protocol.read_bytes())
    source_path = root/'evidence/observed_start.json'
    model = root/'models/frozen_scene/model.xml'
    need(sha(source_path)==p['source_sha256'] and sha(model)==p['model_sha256'],'Stimulus source/model digest mismatch')
    source=json.loads(source_path.read_bytes())
    camera=Preview(model,source)
    observed=np.array(source['qpos'][:6])
    maximum=np.array(p['discrete_limits'])
    min_px,max_px=p['crop_extent_px_range']; pad=p['non_crop_margin_px']
    width,height=camera.k[-2:]
    score={}
    candidates={}
    count=0
    per_family={'N2':0,'N3':0}
    with (out/'geometry_grid.csv').open('x',encoding='utf-8',newline='') as stream:
        grid = csv.writer(stream)
        grid.writerow([f'delta_Joint{i}_rad' for i in range(1,7)]+
                      ['range_ok','center_in_image','radial_toward_m','min_u','min_v','max_u','max_v','status'])
        for delta in product(*p['joint_delta_grid_rad']):
            count += 1
            q=observed+delta
            if not inside_joint_range(camera, q):
                grid.writerow([*delta, False,'','','','','','','joint_range_rejected'])
                continue
            d=projection(camera,q)
            lo,low,hi,high=d['projected_box_uvuv']
            proposed=[]
            if d['range_ok'] and d['center_in_image'] and d['radial_toward_m']<=p['no_camera_approach_beyond_m']:
                if min_px <= hi-width+1 <= max_px and lo >= pad and low >= pad and high <= height-1-pad:
                    proposed.append(('N2',hi-width+1))
                if min_px <= high-height+1 <= max_px and lo >= pad and low >= pad and hi <= width-1-pad:
                    proposed.append(('N3',high-height+1))
            grid.writerow([*delta,d['range_ok'],d['center_in_image'],d['radial_toward_m'],lo,low,hi,high,
                           '|'.join(name for name,_ in proposed) or 'geometry_not_selected'])
            normalized=np.abs(delta)/maximum
            for name,crop in proposed:
                per_family[name]+=1
                # Round equal travel scores to 12 digits before deterministic ties.
                trial=(round(float(max(normalized)),12),round(float(sum(normalized)),12),abs(crop-25),delta)
                if name not in candidates or trial < score[name]:
                    candidates[name]=dict(goal_rad=q.tolist(),delta_rad=list(delta),crop_extent_px=crop,
                                          geometry=d,ranking=list(trial[:3]))
                    score[name]=trial
    normal_delta=[0.,0.,0.,0.,p['fixed_normal_Joint5_delta_rad'],0.]
    normal_q=observed+normal_delta
    normal_geom=projection(camera,normal_q)
    need(inside_joint_range(camera,normal_q) and not normal_geom['frustum_clips_box'] and normal_geom['center_in_image'],
         'Frozen N1 stimulus invalid')
    candidates['N1']=dict(goal_rad=normal_q.tolist(),delta_rad=normal_delta,crop_extent_px=0.,geometry=normal_geom)
    write(out/'selected_stimuli.json',dict(ordered_cases=['N1','N2','N3'],protocol_sha256=sha(protocol),
        model_sha256=p['model_sha256'],source_sha256=p['source_sha256'],
        elapsed_integrations=0,physical_exposures=0,detector_calls=0,grid_count=count,
        candidate_counts=per_family,cases=candidates))


if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    for name in ('root','protocol','output'):
        parser.add_argument('--'+name,type=Path,required=True)
    args=parser.parse_args()
    os.environ['MUJOCO_GL']='disable'
    sys.path.insert(0,str(REUSE/'.runtime/mujoco-3.2.3'))
    select(args.root,args.protocol,args.output)
