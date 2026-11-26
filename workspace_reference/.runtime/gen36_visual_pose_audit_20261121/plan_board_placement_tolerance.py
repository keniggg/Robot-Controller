"""Board placement geometry on the current station horizontal center plane, offline only."""
import json,sys
from pathlib import Path
import numpy as np

MAINT=Path('/home/zhuyupei/ssd_data/实验记录/Robot-Controller/maintenance')
WT=Path('/home/zhuyupei/alicia_wa_full/.worktrees/protocol-v3-upgrade')
sys.path.insert(0,str(MAINT/'gen36_handeye_refit_crosscheck_20261121_a01/inputs'))
sys.path.insert(0,str(WT/'src/alicia_flexible_grasp_supervisor/src'))
from compare_frozen_pairs import MODELS,metric,OPT,sha
from alicia_flexible_grasp.vision.rgbd_rectification import rectification_rgb_valid_mask

def main(station,output):
    raw=next(station.glob('*post_hold_geometry.json'))
    g=json.loads(raw.read_text())
    wf=MAINT/'gen36_coordinate_chain_audit_20261121_a01/current_witnesses.json'
    witness=json.loads(wf.read_text())
    poses={'initial_bare':witness['anchor_feedback_rad'],'supplemental_bare':witness['actual_stationary']['accepted_positions_rad'],'station':g['accepted_positions_rad']}
    intr=g['camera_parameters']['runtime_profile']['geometry_intrinsics']
    assert intr['model']=='none' and not any(intr['coeffs'])
    W,H=intr['width'],intr['height']
    mask=rectification_rgb_valid_mask(g['camera_parameters'],(H,W));assert mask is not None
    # Sufficient rectangular support for the entire padded projected board including outer grid corners.
    t=next(k for k in range(100) if mask[k:H-k,k:W-k].all())
    corners=np.array([[-.09,-.0675,0.],[.09,-.0675,0.],[.09,.0675,0.],[-.09,.0675,0.]])
    fixed_center=np.array([.09,.0675,0.,1.])
    params={}
    transforms={}
    A3=None
    for model,(urdf,uh,yaml,yh) in MODELS.items():
        assert sha(urdf)==uh and sha(yaml)==yh
        fk=metric.MetricFk(urdf.read_text());hand=metric.handeye(yaml)[0]
        G=fk(poses['station'])@hand@np.array(g['T_camera_board'])
        if model=='deployed':np.testing.assert_allclose(G,g['T_base_board'],atol=1e-9);A3=G
        long=G[:3,0].copy();long[2]=0;long/=np.linalg.norm(long)
        short=G[:3,1].copy();short[2]=0;short-=long*(long@short);short/=np.linalg.norm(short)
        params[model]=(G,long,short)
        transforms[model]={k:np.linalg.inv(fk(q)@hand@OPT) for k,q in poses.items()}
    K=np.array([[intr['fx'],0,intr['cx']],[0,intr['fy'],intr['cy']],[0,0,1.]])
    def corners_relative(rot,model):
        G,ux,uy=params[model];center=(G@fixed_center)[:3]
        theta=np.radians(rot)*np.sign(np.cross(ux,uy)[2])
        R=np.array([[np.cos(theta),-np.sin(theta),0],[np.sin(theta),np.cos(theta),0],[0,0,1.]])
        return center+corners@G[:3,:3].T@R.T
    # Signed grid coordinates are millimetres along the two board edges as projected onto the horizontal plane.
    a=np.arange(-250,251,5);X,Y=np.meshgrid(a,a);xy=np.column_stack((X.ravel(),Y.ravel()))
    def projections(model,rot,z,vertex):
        G,ux,uy=params[model];h=transforms[model][vertex]
        base=corners_relative(rot,model)
        points=base[None,:,:]+(z@np.array([ux,uy])*.001)[:,None,:]
        pc=points@h[:3,:3].T+h[:3,3];uv=pc@K.T;uv=uv[:,:,:2]/pc[:,:,2:]
        depth=pc[:,:,2].min(axis=1)
        edge=np.min(np.stack([uv[:,:,0],W-1-uv[:,:,0],uv[:,:,1],H-1-uv[:,:,1]]),axis=(0,2))
        return uv,depth,edge
    def exact(z,rot):
        result={}
        for model in MODELS:
            result[model]={}
            for vertex in poses:
                uv,depth,edge=projections(model,rot,z[None,:],vertex)
                pts=uv[0];pad=45
                boxlo=np.maximum(0,np.floor(pts.min(axis=0)-pad).astype(int));boxhi=np.minimum([W,H],np.ceil(pts.max(axis=0)+pad).astype(int)+1)
                valid=bool((boxhi>boxlo).all() and mask[boxlo[1]:boxhi[1],boxlo[0]:boxhi[0]].all())
                result[model][vertex]=dict(uv=pts.tolist(),center_uv=(pts.mean(axis=0)).tolist(),minimum_depth_m=float(depth[0]),
                    full_board_edge_px=float(edge[0]),valid_rgb_45px_padded_box=valid,accepted=bool(depth[0]>=.12 and edge[0]>=20 and valid))
        return result
    # Prefer no rotation, then common solution under both historically verified model pairs and all three poses.
    selected=None;rotations=list(range(-89,91,1));selected_score=-1e9
    scans=[]
    for rot in rotations:
        worst_edge=np.full(len(xy),np.inf); clearance=np.full(len(xy),np.inf)
        elig=np.ones(len(xy),bool)
        for model in MODELS:
            for vertex in poses:
                G,ux,uy=params[model];h=transforms[model][vertex]
                base=corners_relative(rot,model)@h[:3,:3].T+h[:3,3]
                shift=(xy@np.array([ux,uy])*.001)@h[:3,:3].T
                edge_goal=max(20.,t+46)
                for vec,offset in [([0,0,1],-.12),([1,0,(intr['cx']-edge_goal)/intr['fx']],0),
                    ([-1,0,(W-1-edge_goal-intr['cx'])/intr['fx']],0),
                    ([0,1,(intr['cy']-edge_goal)/intr['fy']],0),
                    ([0,-1,(H-1-edge_goal-intr['cy'])/intr['fy']],0)]:
                    vec=np.asarray(vec);clearance=np.minimum(clearance,((base@vec).min()+shift@vec+offset)/np.linalg.norm(vec))
                _,d,e=projections(model,rot,xy,vertex)
                elig &= d>=.12
                worst_edge=np.minimum(worst_edge,e)
        enough=elig & (worst_edge >= max(20.,t+46))
        scans.append(dict(rotation_deg=rot,interior_candidates=int(enough.sum()),
                          best_minimum_edge_px=float(np.max(worst_edge[elig])) if elig.any() else None))
        if not enough.any():continue
        ids=np.flatnonzero(enough);idx=ids[np.argmax(clearance[ids])]
        if clearance[idx]<=selected_score:continue
        selected_score=clearance[idx]
        direct=exact(xy[idx],rot)
        assert all(x['accepted'] for y in direct.values() for x in y.values())
        selected=dict(guaranteed_uniform_3D_translation_radius_mm=float(1000*clearance[idx]),rotation_deg=rot,center_shift_board_horizontal_mm=xy[idx].tolist(),model_projections=direct,
                      worst_all_pose_model_edge_px=float(worst_edge[idx]))
    orig=exact(np.zeros(2),0)
    # Actual nominal central pixel from ray intersection (vertex average is a quad centroid, not projected physical center).
    if selected:
        z=np.asarray(selected['center_shift_board_horizontal_mm'])
        G,ux,uy=params['deployed'];c=(G@fixed_center)[:3];new=c+z[0]*ux*.001+z[1]*uy*.001
        def uv(c):
            p=transforms['deployed']['station']@np.r_[c,1.];v=K@p[:3];return v[:2]/v[2]
        selected.update(current_center_base_m=c.tolist(),suggested_center_base_m=new.tolist(),
                        current_center_pixel=uv(c).tolist(),suggested_center_pixel=uv(new).tolist(),
                        moved_rotated_long_plus_vector_uv=(uv(new+.05*(np.r_[np.cos(np.radians(rot:=selected['rotation_deg']))*ux[:2]+np.sin(np.radians(rot))*uy[:2],0]))-uv(new)).tolist(),
                        board_plus_long_edge_pixel_vector=(uv(c+.05*ux)-uv(c)).tolist(),board_plus_short_edge_pixel_vector=(uv(c+.05*uy)-uv(c)).tolist())
    out=dict(source_geometry=str(raw),source_sha256={str(raw):sha(raw),str(wf):sha(wf)},q_rad=poses,intrinsics=intr,
             grid_m=[.18,.135],current_grid=orig,choice=selected,grid_scan=scans,mask_inset_px=t,
             mask_sha256=g['camera_parameters']['runtime_profile']['rectification']['rgb_valid_mask_sha256'],
             assumptions='At each model the actual observed current board pose is rebuilt from that paired model before projecting into the anchored and supplemental archived poses. Grid 5mm along orthogonalized board-edge horizontal projections, center height fixed to current, rotation about vertical. Full 180x135mm checker grid; unknown paper margin excluded. Same fixed board assumed. Conservative 45px rectangular support padding with no extra blanket margin. Maximin 3D corner clearance to all conservative frustum side planes (49px) and 120mm near plane among both models and three poses on 5mm and 1deg grid. Geometry only; no path/collision or observation quality claimed.')
    with output.open('x') as f:json.dump(out,f,indent=2,allow_nan=False)
    print('current',[(k,round(v['full_board_edge_px'],1),v['accepted']) for k,v in orig['deployed'].items()])
    print('choice',{k:v for k,v in selected.items() if k!='model_projections'} if selected else None)
if __name__=='__main__':
    main(Path(sys.argv[1]),Path(sys.argv[2]))
