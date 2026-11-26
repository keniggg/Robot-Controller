"""Offline FK replay of saved measured feedback against A03 support planes; no device interfaces."""
import csv
import hashlib
import json
import sys
from pathlib import Path
import numpy as np
import rosbag

M=Path('/home/zhuyupei/ssd_data/实验记录/Robot-Controller/maintenance')
N=M/'gen36_board_resume_real_a03'
WT=Path('/home/zhuyupei/alicia_wa_full/.worktrees/protocol-v3-upgrade')
sys.path.insert(0,str(WT/'src/alicia_flexible_grasp_supervisor/src'))
from alicia_flexible_grasp.grasp import gripper_geometry as gg
from alicia_flexible_grasp.robot import observation_path_guard as pg

def sha(path):
    dig=hashlib.sha256()
    with path.open('rb') as f:
        for chunk in iter(lambda:f.read(1024*1024),b''):
            dig.update(chunk)
    return dig.hexdigest()

sources={}
def read(path):
    sources[str(path)]=sha(path)
    return json.loads(path.read_bytes())

w=read(M/'gen36_coordinate_chain_audit_20261121_a01/current_witnesses.json')
r=Path(w['record']);manifest=read(r/'manifest.json')
assert manifest['state']=='complete' and manifest['result']=='failure'
bag=r/'keyframes.bag';sources[str(bag)]=sha(bag);assert sources[str(bag)]==w['bag_sha256']
place=read(N/'rotation_model/board_placement_s27_tolerance.json')
plane_src=Path(place['source_geometry'])
geo=read(plane_src);prop=read(plane_src.parent/'proposal.json')
assert read(plane_src.parent/'terminal.json')['archive_writer']['archive_complete']
uf=plane_src.parent/'robot_description.urdf';sources[str(uf)]=sha(uf);assert sources[str(uf)]==prop['robot_description_sha256']
for p in (Path(gg.__file__),Path(pg.__file__),WT/'.runtime/bounded_joint_response_diagnostic.py',Path(__file__)):
    sources[str(p.resolve())]=sha(p)
arm=['Joint%d'%i for i in range(1,7)]
names=arm+['right_finger']
fk=pg.SerialUrdfFk(uf.read_text(), arm)
grip=gg.GripperGeometry(.05,.002,np.array([.0434,.0286,.06]),np.array([.1175,.155,.0774]),.003)
G=np.array(geo['T_base_board'])
np.testing.assert_allclose(fk(geo['accepted_positions_rad'][:6]),geo['T_base_tool'],rtol=0,atol=1e-8)
c0=G@np.array([.09,.0675,0,1]);c0=c0[:3]
n=G[:3,2].copy()
if n[2]<0:n=-n
n/=np.linalg.norm(n)
ch=place['choice'];c1=np.array(ch['suggested_center_base_m'])
np.testing.assert_allclose(c0,ch['current_center_base_m'],atol=1e-12)
sign=np.sign(np.cross(G[:3,0],G[:3,1])[2]);angle=np.deg2rad(ch['rotation_deg'])*sign
rot=np.array([[np.cos(angle),-np.sin(angle),0],[np.sin(angle),np.cos(angle),0],[0,0,1.]])
planes={'s27_unmoved':(n,c0),'planned_same_height_tilt_rotated':(rot@n,c1),'horizontal_at_same_center_height':(np.array([0.,0.,1.]),c0)}
with rosbag.Bag(str(bag)) as b:
    goal,=[m for _,m,_ in b.read_messages(topics=['/alicia_controller/follow_joint_trajectory/goal'])]
    res,=[m for _,m,_ in b.read_messages(topics=['/alicia_controller/follow_joint_trajectory/result'])]
    assert goal.goal_id.id==res.status.goal_id.id and res.status.status==3 and res.result.error_code==0
    goal_ns,res_ns=goal.header.stamp.to_nsec(),res.header.stamp.to_nsec()
    entries=[]
    for _,msg,t in b.read_messages(topics=['/alicia_d/accepted_joint_states']):
        assert msg.header.frame_id=='sdk_measured' and sorted(msg.name)==sorted(names)
        q=np.asarray([msg.position[msg.name.index(k)] for k in names])
        entries.append((msg.header.stamp.to_nsec(),t.to_nsec(),q))
assert all(a[0]<z[0] for a,z in zip(entries,entries[1:]))
stamps=np.array([x[0] for x in entries])
i0=np.searchsorted(stamps,w['anchor_ns'],side='right')-1
i1=np.searchsorted(stamps,w['arrival_ns'],side='left')
sel=entries[i0:i1+1]
np.testing.assert_allclose(sel[0][2][:6],w['anchor_feedback_rad'],rtol=0,atol=1e-12)
np.testing.assert_allclose(sel[-1][2][:6],w['actual_stationary']['accepted_positions_rad'],rtol=0,atol=1e-12)
def calc(q):
    tool=fk(q[:6])
    parts=[];xyz=[]
    for body,center,size in gg._stage_boxes(np.eye(4),grip,float(q[6]),'y','z'):
        corners=gg._box_corners(center,np.eye(3),size)
        xyz.extend(corners@tool[:3,:3].T+tool[:3,3]);parts.extend([body]*8)
    xyz=np.asarray(xyz); memo={}
    for key,(normal,center) in planes.items():
        height=(xyz-center)@normal*1000
        i=int(np.argmin(height)); memo[key]=(float(height[i]),parts[i])
    return memo
table=[]
for ns,bag_ns,q in sel:
    values=calc(q)
    row=dict(stamp_ns=ns,bag_stamp_ns=bag_ns,seconds_from_goal=(ns-goal_ns)/1e9,
             active_goal=bool(goal_ns<=ns<=res_ns),finger_m=q[6])
    row.update(zip([s+'_deg' for s in arm],np.degrees(q[:6])))
    for k,(h,part) in values.items():row[k+'_mm']=h;row[k+'_body']=part
    table.append(row)
def summary(k,rows):
    h=np.array([r[k+'_mm'] for r in rows])
    below=h<40;groups=[];inds=np.flatnonzero(below)
    for span in np.split(inds,np.flatnonzero(np.diff(inds)!=1)+1) if len(inds) else []:
        x,y=int(span[0]),int(span[-1])
        groups.append(dict(first=rows[x],last=rows[y],counts=len(span)))
    return dict(start_mm=float(h[0]),finish_mm=float(h[-1]),min_mm=float(h.min()),max_mm=float(h.max()),
                min_row=rows[int(np.argmin(h))],count=len(h),under_40mm=int(below.sum()),under_zero=int((h<0).sum()),under_40_spans=groups)
def compact(r):return {k:r[k] for k in ('stamp_ns','seconds_from_goal','Joint2_deg','Joint3_deg','finger_m')}
results={k:{s:summary(k,subset) for s,subset in [('anchor_through_arrival',table),('during_controller_goal',[r for r in table if r['active_goal']])]} for k in planes}
traj=goal.goal.trajectory
assert list(traj.joint_names)==arm
rows_goal=[{'time_from_start_ns':p.time_from_start.to_nsec(),'q_rad':list(p.positions)} for p in traj.points]
report=dict(note='Counterfactual nominal distances to the infinite support plane using the historically measured joint and finger positions with no interpolated samples. Finger and palm boxes are the checker model. These are not current measured clearances, the entire swept trajectory, or a physical certificate.',
    sources=sources,run=r.name,topic='/alicia_d/accepted_joint_states',bag_topic_total=len(entries),goal_id=goal.goal_id.id,goal_stamp_ns=goal_ns,
    controller_result_stamp_ns=res_ns,goal_planned_points=rows_goal,recorded_anchor_ns=w['anchor_ns'],recorded_arrival_ns=w['arrival_ns'],
    sample_max_gap_ms=float(np.diff([r['stamp_ns'] for r in table]).max()/1e6),
    models={k:dict(unit_normal_base=a.tolist(),point_m_base=b.tolist()) for k,(a,b) in planes.items()},
    planned_shift=ch['center_shift_board_horizontal_mm'],planned_rotation_deg=ch['rotation_deg'],results=results)
out=Path(sys.argv[1]);cs=out/'bare_history_joint_clearance.csv';js=out/'bare_history_joint_clearance.json'
with cs.open('x') as f:
    writer=csv.DictWriter(f,list(table[0]));writer.writeheader();writer.writerows(table)
report.update(csv=str(cs),csv_sha256=sha(cs))
with js.open('x') as f:json.dump(report,f,indent=2,allow_nan=False)
for k,m in results.items():
    a=m['during_controller_goal'];b=m['anchor_through_arrival']
    print(k,'while goal',a['count'],'start end min',np.round([a['start_mm'],a['finish_mm'],a['min_mm']],3),'body',a['min_row'][k+'_body'],'lt40',a['under_40mm'],'unbracketed',b['under_40mm'],'min-keys',compact(a['min_row']),'spans',[(x['counts'],compact(x['first']),compact(x['last'])) for x in a['under_40_spans']])
print('max gap ms',report['sample_max_gap_ms'],'goal duration sec',(res_ns-goal_ns)/1e9,'all',len(table),'goal knots',len(rows_goal))
