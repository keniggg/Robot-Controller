"""Offline receipt and fixed-board single-action comparisons, no ROS or bag access."""
import os, sys, json, hashlib, itertools
from pathlib import Path
import numpy as np
import cv2
cv2.setNumThreads(1)
def freeze(e,a):
    if e in ('socket.connect','socket.bind','socket.sendto','subprocess.Popen','os.system'):raise RuntimeError(e)
sys.addaudithook(freeze)
out=Path(__file__).resolve().parent
root=Path('/home/zhuyupei/ssd_data/实验记录/Robot-Controller/maintenance')
sources={}
def register(path):
    p=Path(path); data=p.read_bytes(); sources[str(p)]=hashlib.sha256(data).hexdigest();return data
def read(path):return json.loads(register(path))
mats=lambda x:np.array(x,dtype=float)
def lin(x):return np.asarray(x).tolist()
def stats(x):
    return dict(zip(['min','p05','median','p95','max'],[float(t) for t in np.percentile(x,[0,5,50,95,100])]))
center=mats([.09,.0675,0.,1.])
originref=read('/tmp/gen5_after_recenter_latest_vs_origin.json')
handeye=None; finger=None; profile=None
def simplify(x,station):
    global finger,profile
    cb=mats(x['T_camera_board']); bb=mats(x['T_base_board'])
    q=x['quality']; assert q['pose_ok'] and not q['camera_model_change_latched']
    assert q['board_size']==[12,9] and abs(q['square_length_m']-.015)<1e-6
    if finger is None:finger=q['camera_model_fingerprint']
    assert finger==q['camera_model_fingerprint']
    if station:
        bc=mats(x['T_base_camera']); angles=x['q_rad'][:6]; stamp=x['stamp_ns']
        assert len(x['bracketing_joint_stamps'])==2
    else:
        h=mats(x['T_tool_camera']);assert np.max(abs(h-handeye))<1e-9
        bc=mats(x['T_base_tool'])@h;angles=x['accepted_positions_rad'][:6];stamp=x['source_stamp_ns']; assert x['fk_translation_match_m']<1e-6
    assert np.max(abs(bc@cb-bb))<1e-6
    return dict(stamp=int(stamp),q=mats(angles),cb=cb,bc=bc,bb=bb,center=(bb@center)[:3],count=q['charuco_count'],rms=q['reprojection_rms_px'])
def rv(a):return cv2.Rodrigues(np.ascontiguousarray(a))[0].reshape(3)*180/np.pi
def angle(r):
    return float(np.rad2deg(np.arctan2(.5*np.linalg.norm([r[2,1]-r[1,2],r[0,2]-r[2,0],r[1,0]-r[0,1]]),.5*(np.trace(r)-1))))
def relative(a,b):
    v=a['cb'][:3,:3]@b['cb'][:3,:3].T
    r=a['bc'][:3,:3].T@b['bc'][:3,:3]
    w=rv(v); t=rv(r); delta=(b['center']-a['center'])*1000
    assert np.linalg.norm(w)>.1 and np.linalg.norm(t)>.1
    axis1=w/np.linalg.norm(w);axis2=t/np.linalg.norm(t)
    return dict(fk_deg=angle(r),rgb_deg=angle(v),rgb_minus_fk_deg=angle(v)-angle(r),axis_separation_deg=float(np.rad2deg(np.arccos(np.clip(axis1@axis2,-1,1)))),rotation_vector_disagreement_deg=angle(r.T@v),axis_rgb_in_first_camera=lin(axis1),axis_fk_in_first_camera=lin(axis2),center_delta_base_mm=lin(delta),center_shift_mm=float(np.linalg.norm(delta)),abs_board_normal_shift_mm=float(abs(delta@a['bb'][:3,2])))
names=['gen5_wide_view_reposition_20261123T061040095360Z_initial_j4','gen5_wide_elbow_detour_20261123T062240789133Z_s01_j2','gen5_wide_elbow_detour_20261123T062240789133Z_s02_j5','gen5_wide_elbow_detour_20261123T062240789133Z_s03_j3','gen5_wide_elbow_recenter_20261123T063007313432Z_s01_j1','gen5_wide_elbow_recenter_20261123T063007313432Z_s02_j5','gen5_wide_elbow_recenter_20261123T063007313432Z_s03_j3']
steps=[];all_rows={};used=[]
def store(r,src):
    if r['stamp'] in all_rows:
        old=all_rows[r['stamp']]
        assert np.max(abs(old['bb']-r['bb']))<1e-6 and np.max(abs(old['q']-r['q']))<1e-7
        return
    all_rows[r['stamp']]=r;used.append(dict(stamp_ns=r['stamp'],source=str(src),q_deg=lin(np.rad2deg(r['q'])),corners=r['count'],rms=r['rms']))
for n in names:
    p=root/n;term=read(p/'terminal.json');e=[json.loads(s) for s in register(p/'events.jsonl').splitlines()];cmd=[v for v in e if v['event']=='command'];assert len(cmd)==1 and term['commands_published']==1
    assert (p/'robot_description.urdf').is_file() and hashlib.sha256(register(p/'robot_description.urdf')).hexdigest()==originref['urdf_sha256']
    data={}
    for src in sorted(p.glob('*_geometry.json')):
        x=read(src)
        if handeye is None:handeye=mats(x['T_tool_camera'])
        r=simplify(x,False); store(r,src);data[src.name[:-len('_geometry.json')]]=r
        f=read(src.with_name(src.name.replace('_geometry.json','_board_observation.json')))
        assert int(f['source_stamp_ns'])==r['stamp'] and np.array_equal(mats(f['point_board_m']),center[:3])
    label=cmd[0]['label'];pre=data[label+'_precommand_0'];post=data.get(label+'_post_hold');hold=[v for v in e if v['event']=='extended_stationary_hold' and v['label']==label];state=term['status']
    if state=='completed':
        assert post and len(hold)==1 and hold[0]['hold_duration_sec']==20
    else:assert n==names[-1] and post is None and not hold
    steps.append((n,state,label,cmd[0]['command_stamp_ns'],pre,post,term,hold))
passives=[]
for st in ['fixed_board_passive_20261123T060620749636Z','fixed_board_passive_20261123T062541199506Z','fixed_board_passive_20261123T063252678718Z']:
    d=Path(originref['second']).parent/st
    f=d/'station_frames.json';data=read(f);assert len(data)==read(d/'station_summary.json')['accepted']
    for r in data:store(simplify(r,True),f)
    passives.append(dict(name=st,frames=len(data),first_ns=data[0]['stamp_ns'],last_ns=data[-1]['stamp_ns']))
    if st.endswith('063252678718Z'):late=[all_rows[int(r['stamp_ns'])] for r in data]
def group(lo,hi,q):
    return sorted([r for r in all_rows.values() if lo<r['stamp']<hi and np.max(abs(r['q']-q))<1.e-8],key=lambda r:r['stamp'])
def static(rows):
    z=[(angle(a['cb'][:3,:3]@b['cb'][:3,:3].T),1000*np.linalg.norm(a['center']-b['center'])) for a,b in itertools.combinations(rows,2)]
    return dict(n=len(rows),ranges_ns=[rows[0]['stamp'],rows[-1]['stamp']],static_rgb_deg=(None if not z else stats([a for a,b in z])),static_center_mm=(None if not z else stats([b for a,b in z])))
results=[]
for i,(n,state,label,cmdstamp,pre,post,term,hold) in enumerate(steps):
    ispassive=post is None
    if ispassive:post=late[len(late)//2]
    assert pre['stamp']<cmdstamp<post['stamp']
    xp=group(steps[i-1][3] if i else 0,cmdstamp,pre['q']); yp=group(cmdstamp,steps[i+1][3] if i+1<len(steps) else 2**63,post['q'])
    assert xp and yp
    direct=relative(pre,post); replicates=[relative(a,b) for a,b in itertools.product(xp,yp)]
    groupdata={k:stats([v[k] for v in replicates]) for k in ['fk_deg','rgb_deg','rgb_minus_fk_deg','axis_separation_deg','rotation_vector_disagreement_deg','center_shift_mm','abs_board_normal_shift_mm']}
    results.append(dict(step=n,state=state,reason=term.get('reason'),failed_post_source='middle timestamp exposure of all 84 accepted at later passive station, with full distribution below' if ispassive else None,
                        pre_ns=pre['stamp'],command_ns=cmdstamp,post_ns=post['stamp'],q_change_deg=lin(np.rad2deg(post['q']-pre['q'])),n_frames_pre=static(xp),n_frames_post=static(yp),cross_n=len(replicates),one_pair=direct,all_same_state_combinations=groupdata,post_measured_hold=hold))
with (out/'audit.json').open('x') as f:json.dump(dict(sources=sources,steps=results,passives=passives,observations=used,board_geometry_fingerprint=finger,urdf_sha256=originref['urdf_sha256'],origin_ref=originref),f,ensure_ascii=False,indent=2,allow_nan=False)
for r in results:
    a=r['one_pair'];p=r['n_frames_pre'];q=r['n_frames_post'];k=r['all_same_state_combinations']
    print(r['step'].split('Z_')[1],r['state'],np.rad2deg(0)+mats(r['q_change_deg']).round(2),[round(a[w],4) for w in ('rgb_deg','fk_deg','rgb_minus_fk_deg','axis_separation_deg','center_shift_mm','abs_board_normal_shift_mm')], [round(k['rgb_minus_fk_deg'][w],4) for w in ('min','max')],[round(k['center_shift_mm'][w],3) for w in ('min','max')],[(s['n'],round(s['static_rgb_deg']['max'],3) if s['static_rgb_deg'] else None,round(s['static_center_mm']['max'],3) if s['static_center_mm'] else None) for s in (p,q)])
