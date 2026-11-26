"""One pre-registered original-wrist FK search. No control writes, stepping, rendering or inference."""
from pathlib import Path
import csv
import hashlib
import json
import sys
import numpy as np
from scipy.spatial import ConvexHull

D=Path(__file__).resolve().parents[1];V=D.parent
P=V/'SIM-VT-OBSPOSE-03_20261122T093211Z_dc1228'
Q=V/'SIM-VT-OBSPOSE-02_20261122T090810Z_26f7d7'
G=V/'SIM-VT-OBSPOSE-01_20261122T082246Z_bcd240'
R=V/'SIM-VT-M3-REAPPEAR-01_20261122T055733Z_d27877'
TRACK=V/'SIM-VT-OBSPOSE-03-TRACK-DIAG-01_20261122T103208Z_b1f984'
def read(p):return json.loads(p.read_bytes())
def sha(p):return hashlib.sha256(p.read_bytes()).hexdigest()
def save(p,obj):
    with p.open('x') as f:json.dump(obj,f,ensure_ascii=False,allow_nan=False,indent=2);f.write('\n')
frozen={};indices={}
def verify(p):
    base=V/p.relative_to(V).parts[0]
    if base not in indices:indices[base]={a[1].removeprefix('./') if hasattr(str,'removeprefix') else a[1].lstrip('./'):a[0] for s in (base/'SHA256SUMS').read_text().splitlines() if len(a:=s.split('  ',1))==2}
    h=sha(p);assert indices[base][str(p.relative_to(base))]==h,p
    frozen[str(p)]=h
def main():
    cfg=read(D/'configs/pose_search.json');objective=read(D/'configs/pose_objective.json')
    assert objective['before_any_search'] and objective['search_protocol_sha256']==sha(D/'configs/pose_search.json')
    source=P/'audit/init/independent_camera_settled/observed_start.json';route=P/'configs/native_routes_frozen_AB.json';cal=Path(read(G/'configs/geometric_match_protocol.json')['sources']['handeye'])
    paths=[source,route,cal,P/'plans/native_formal_reference.npz',P/'plans/native_formal_reference.json',P/'results/final_two_feedback_rows.jsonl',P/'results/formal_stop_geometry.json',P/'configs/native_roster_frozen_AB.json',Q/'source_snapshot/near_geometry.py',Q/'geometry/finalists.json',Q/'geometry/new_A_frozen.json',Q/'configs/design_search.json',Q/'audit/camera_reuse.json',G/'source_snapshot/geometric_pair.py',G/'configs/geometric_match_protocol.json',R/'models/frozen_scene/model.xml',R/'source_snapshot/native/reappear_geometry.py',R/'configs/observation_vision.json',R/'evidence/historical_nominal_carton_pose.json',TRACK/'candidate_trajectories/fixed_endpoint_whole_mujoco.json',TRACK/'candidate_trajectories/fixed_endpoint_A.json',TRACK/'candidate_trajectories/design.json']
    paths+=list((R/'models/frozen_scene/assets').glob('*'))
    for p in paths:verify(p)
    sys.path.insert(0,str(G/'source_snapshot'));import geometric_pair as g
    m=g.m; d=g.d; cfg_fk=read(R/'configs/observation_vision.json')
    assert frozen[str(R/'models/frozen_scene/model.xml')]==cfg_fk['model_sha256']
    st=read(source);rr=read(route);oldA=np.array(rr['positions']['A']);oldB=np.array(rr['positions']['B'])
    assert sha(source)==rr['measured_source']['sha256'] and sha(Q/'geometry/finalists.json')==rr['geometric_sources'][0]['sha256']
    matrix=np.load(P/'plans/native_formal_reference.npz');phase=matrix['phase'];refs=matrix['refs']
    assert np.array_equal(refs[phase=='hold_A'][0,:6],oldA) and np.array_equal(refs[-1,:6],oldB) and np.all(refs[:,6:8]==st['ctrl'][6:8])
    d.qpos[:]=st['qpos'];d.qpos[6:8]=st['ctrl'][6:8]
    initial_ctrl=d.ctrl.copy()
    g.mj.mj_kinematics(m,d);g.mj.mj_camlight(m,d)
    g.tar=d.xpos[g.pr.body].copy()
    g.vertices=np.vstack((g.pr.box@d.geom_xmat[g.pr.geom].reshape(3,3).T+d.geom_xpos[g.pr.geom],g.pr.skin@d.xmat[g.pr.body].reshape(3,3).T+g.tar))
    bid=m.body('Link6').id; cid=g.pr.camera
    T=np.identity(4);T[:3,:3]=d.xmat[bid].reshape(3,3).T@d.cam_xmat[cid].reshape(3,3);T[:3,3]=(d.cam_xpos[cid]-d.xpos[bid])@d.xmat[bid].reshape(3,3)
    assert np.max(abs(T-np.array(read(cal)['T_palm_camera_gl'])))<1e-10
    # Box-axis separating distances are metric conservative bounds for these finite solid shapes.
    fingers={}
    for body in ('Link7','Link8'):
        ids=[i for i in range(m.ngeom) if m.geom_bodyid[i]==m.body(body).id and (m.geom_contype[i] or m.geom_conaffinity[i])]
        assert len(ids)==1;gi=ids[0];mid=m.geom_dataid[gi];off=m.mesh_vertadr[mid];verts=m.mesh_vert[off:off+m.mesh_vertnum[mid]].astype(float)
        fingers[body]=(gi,verts[ConvexHull(verts).vertices])
    boxes={n:m.geom(n).id for n in ('target_obb','carton_work_support_geom')}
    def distances():
        result={}
        for name,(i,v) in fingers.items():
            vw=v@d.geom_xmat[i].reshape(3,3).T+d.geom_xpos[i]
            for b,bi in boxes.items():
                body=(vw-d.geom_xpos[bi])@d.geom_xmat[bi].reshape(3,3)
                unit_gap=np.maximum(body.min(0)-m.geom_size[bi],-m.geom_size[bi]-body.max(0))
                result[name+'__'+b+'_lower_m']=float(np.linalg.norm(np.maximum(unit_gap,0)))
        return result
    def original(q):return g.observation(*g.pose(q))
    def photo(o,ref):
        a=np.asarray(ref['rotation_world_from_optical_cv']);r=np.asarray(o['rotation_world_from_optical_cv'])
        opd=np.degrees(np.arccos(np.clip((np.trace(a.T@r)-1)/2,-1,1)))
        direction=g.ang(np.array(o['target_to_camera_unit_world']),np.array(ref['target_to_camera_unit_world']))
        z=min(o['axial_m'],ref['axial_m']); area=o['full_area_px2']/ref['full_area_px2']
        hlim=1+g.fx*.003/z; slim=np.log(z/(z-.003))+np.log1p(1/np.sqrt(min(o['full_area_px2'],ref['full_area_px2'])))
        du=o['target_center_uv_px'][0]-ref['target_center_uv_px'][0]
        diff=dict(optical_center_offset_m=float(np.linalg.norm(np.asarray(o['camera_world_m'])-ref['camera_world_m'])),range_delta_mm=(o['range_m']-ref['range_m'])*1000,axial_delta_mm=(o['axial_m']-ref['axial_m'])*1000,camera_rotation_deg=float(opd),target_view_deg=float(direction),full_area_ratio=float(area),horizontal_shift_px=float(du),horizontal_limit_px=float(hlim),abs_log_scale=float(abs(.5*np.log(area))),log_scale_limit=float(slim))
        diff['strict']=bool(abs(diff['range_delta_mm'])<=3 and abs(diff['axial_delta_mm'])<=3 and opd<=1 and direction<=1 and abs(du)<=hlim and diff['abs_log_scale']<=slim)
        return diff
    def detailed(i,q,a,b):
        obs=original(q);geom=distances()
        g.mj.mj_forward(m,d);p=g.pr.sample(d);assert abs(obs['fov_ratio']-p['fov_ratio'])<1e-10
        pts=[]
        for c in d.contact[:d.ncon]:
            n=[m.geom(c.geom1).name or f'geom{c.geom1}',m.geom(c.geom2).name or f'geom{c.geom2}']
            pts.append(dict(geom=n,body=[m.body(m.geom_bodyid[c.geom1]).name,m.body(m.geom_bodyid[c.geom2]).name],dist_m=float(c.dist),efc_address=int(c.efc_address)))
        return dict(sample_index=i,q_rad=q.tolist(),finger_reference_m=d.qpos[6:8].tolist(),optics=obs,vs_old_A=photo(obs,a),vs_old_B=photo(obs,b),pair_lower_bounds=geom,min_lower_m=min(geom.values()),static_contacts=pts,unapproved_static_contacts=[r for r in pts if set(r['geom'])!=set(boxes)],joint_headroom_rad=np.minimum(q-g.qlo,g.qhi-q).tolist())
    a,b=original(oldA),original(oldB)
    rng=np.random.RandomState(cfg['rng_seed']);samples=np.vstack([oldA+(2*rng.random_sample((cfg['search']['n_per_cluster'],6))-1)*np.array(amp) for amp in cfg['search']['amplitude_rad']])
    columns=['fov_ratio','range_m','full_area_px2','camera_rot_deg','target_view_deg','range_delta_mm','axial_delta_mm','center_offset_m','horizontal_shift_px','relative_area','box_left','box_top','box_right','box_bottom','min_lower_m','L7_target','L7_table','L8_target','L8_table','max_delta_q','l2_q']
    out=np.full((len(samples),len(columns)),np.nan);status=np.empty(len(samples),'i'); eligible=[]; expanded=cfg['expanded']
    for i,q in enumerate(samples):
        if np.any(q<g.qlo) or np.any(q>g.qhi):status[i]=0;continue
        o=original(q)
        if o is None:status[i]=1;continue
        box=o['box_uvuv'];ratio=o['fov_ratio'];out[i,:3]=[ratio,o['range_m'],o['full_area_px2']];out[i,10:14]=box
        if not (.20<=ratio<=.24 and box[0]>=-.5 and box[1]>=-.5 and box[2]<=g.w-.5 and box[3]>g.h-.5):status[i]=2;continue
        ph=photo(o,a);out[i,3:10]=[ph[k] for k in ('camera_rotation_deg','target_view_deg','range_delta_mm','axial_delta_mm','optical_center_offset_m','horizontal_shift_px','full_area_ratio')]
        if not (expanded['range_m'][0]<=o['range_m']<=expanded['range_m'][1] and ph['camera_rotation_deg']<=expanded['orientation_deg'] and ph['target_view_deg']<=expanded['target_view_deg'] and abs(ph['horizontal_shift_px'])<=expanded['horizontal_px'] and expanded['full_area_ratio_relative_A'][0]<=ph['full_area_ratio']<=expanded['full_area_ratio_relative_A'][1]):status[i]=3;continue
        ds=distances(); gap=min(ds.values());md=np.max(abs(q-oldA));sd=np.linalg.norm(q-oldA);out[i,14:]=[gap,*ds.values(),md,sd]
        status[i]=5 if ph['strict'] else 4
        cost=ph['camera_rotation_deg']+ph['target_view_deg']+abs(ph['range_delta_mm'])/3+abs(ph['horizontal_shift_px'])/20
        eligible.append((i,gap,md,cost,ph['strict']))
    np.savez_compressed(D/'geometry/pose_search_all.npz',q_rad=samples,columns=np.array(columns),metrics=out,status=status)
    orig=detailed(-1,oldA,a,b);orig['name']='ORIGINAL_A'; origB=detailed(-2,oldB,a,b);origB['name']='ORIGINAL_B'
    checked={};chosen=[]
    def choose(label,rows):
        for i,*_ in rows:
            if any(r['sample_index']==i for r in chosen):continue
            if i not in checked:checked[i]=detailed(i,samples[i],a,b)
            row=checked[i]
            if not row['unapproved_static_contacts'] and row['min_lower_m']>0:
                chosen.append(dict(row,name=label));break
    choose('STRICT_LOCAL',sorted((r for r in eligible if r[4]),key=lambda r:(-r[1],r[2],r[0])))
    small=[r for r in eligible if r[1]>=.01]
    choose('SMALL_CORRECTION',sorted(small,key=lambda r:(r[2],r[3],r[0])) if small else sorted((r for r in eligible if r[2]<=.10),key=lambda r:(-r[1],r[2],r[0])))
    choose('MAX_MARGIN',sorted(eligible,key=lambda r:(-r[1],r[2],r[0])))
    save(D/'candidate_poses/shortlist.json',dict(original_A=orig,original_B=origB,candidates=chosen,source_model_sha256=cfg_fk['model_sha256'],source_step=st['source_step'],trial_count=0,new_integrations=0,native_full_fcl='separate',nominal_finger_ref=st['ctrl'][6:8],target_free_qpos=st['carton_free_qpos']))
    pre=[json.loads(ln) for ln in (P/'results/final_two_feedback_rows.jsonl').read_text().splitlines()]
    save(D/'geometry/pose_geometry_inputs.json',dict(sources=frozen,mujoco_version=g.mj.__version__,camera_name='unknown_rgbd',camera_parent=m.body(m.cam_bodyid[cid]).name,T_Link6_cameraGL_verified=T.tolist(),T_cameraGL_opticalCV=g.glcv.tolist(),intrinsics_fxfycxcywh=list(g.pr.k),near_far_m=list(g.pr.depth_range),settled_target_qpos=st['carton_free_qpos'],settled_robot_qpos=st['qpos'][:8],original_arm_commands=rr['positions'],last_registered_actual_rows=[{k:v for k,v in r.items() if k in ('step','source_step','simulation_time_s','robot_qpos','ctrl','guard_failure','robot_named_qpos','target_pos_m')} for r in pre],static_model_time_unchanged=bool(d.time==0),control_array_unchanged=bool(np.array_equal(d.ctrl,initial_ctrl)),registered_current=[str(D/'configs/pose_search.json'),str(D/'configs/pose_objective.json')]))
    save(D/'geometry/pose_search_summary.json',dict(status_legend={'0':'outside_arm_limits','1':'optical_depth_clip','2':'outside_A_bottom_only_window','3':'outside_expanded_bounds','4':'eligible_relaxed','5':'eligible_strict'},counts={str(k):int(np.sum(status==k)) for k in range(6)},eligible_geometric=len(eligible),n_offline_fk_joint_samples=len(samples),eligible_lower_bounds_over20mm=sum(r[1]>=.02 for r in eligible),full_static_contact_checks=len(checked)+2,checked_sample_ids=list(checked),not_admitted_ids=[i for i,row in checked.items() if row['unapproved_static_contacts']],small_slot_20mm_is_not_required=True,score_is_certified_pair_lower_bound=True,selected_names=[r['name'] for r in chosen],physical_sources_used=1,independent_new_groups=0))
    print([(r['name'],r['min_lower_m'],r['optics']['fov_ratio']) for r in chosen],flush=True)
if __name__=='__main__':main()