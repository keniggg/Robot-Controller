"""Bounded offline nominal view screen, never publishes or connects."""
import sys, json, hashlib, math, os, time, platform
from pathlib import Path
import numpy as np
from scipy.optimize import least_squares
from scipy.spatial.transform import Rotation
platform.uname()  # Cache local platform metadata before enforcing no subprocesses.
def block(event,args):
 if event in ('socket.connect','socket.bind','socket.sendto','subprocess.Popen','os.system'):raise RuntimeError('offline only')
sys.addaudithook(block)
ROOT=Path('/home/zhuyupei/alicia_wa_full');W=ROOT/'.worktrees/protocol-v3-upgrade';M=Path('/home/zhuyupei/ssd_data/实验记录/Robot-Controller/maintenance');O=Path(__file__).parent
sys.path[:0]=[str(W/'.runtime'),str(W/'src/alicia_flexible_grasp_supervisor/src')]
import audit_joint_metric_identifiability as metric
from alicia_flexible_grasp.grasp.gripper_geometry import GripperGeometry,_stage_boxes,_box_corners
sha=lambda p:hashlib.sha256(p.read_bytes()).hexdigest()
read=lambda p:json.loads(p.read_bytes())
dirs=[p for p in sorted(M.glob('handeye_wide_rotation_20261124T033226347992Z_s*_j6')) if (p/'terminal.json').exists() and read(p/'terminal.json').get('status')=='completed']
P=dirs[-1];terminal=read(P/'terminal.json');assert terminal['archive_writer']['archive_complete'] and terminal['commands_published']==1
F=next(P.glob('*post_hold_geometry.json'));g=read(F);q=np.asarray(g['accepted_positions_rad'])[:6];qd=np.degrees(q)
fk=metric.MetricFk((P/'robot_description.urdf').read_text());assert fk.sha=='7812d6b69e854ed9f37b4e3cbd813ecd53dab3504065b2d04d287abc6fd852e0'
X,Y=np.asarray(g['T_tool_camera']),np.asarray(g['T_base_board']);start=fk(q)@X;camera=g['camera_parameters'];K=camera['runtime_profile']['geometry_intrinsics'];w,h=K['width'],K['height'];assert K['model']=='none'
points=(Y@np.array([[x,y,0,1] for x in (0,.18) for y in (0,.135)]).T).T[:,:3]
grip=GripperGeometry(.05,.002,np.array([.0434,.0286,.06]),np.array([.1175,.155,.0774]),.003)
gripc=np.concatenate([_box_corners(c,np.eye(3),sz) for width in (0.,.05) for _,c,sz in _stage_boxes(np.eye(4),grip,width,'y','z')])
n=Y[:3,2]*np.sign(Y[2,2]);limits=read(M/'gen5_fixed_board_followthrough_chBsdaby/limits.json')
import xml.etree.ElementTree as ET
xml=ET.fromstring((P/'robot_description.urdf').read_text())
lo,hi=np.degrees([[float(xml.find("joint[@name='Joint%d']/limit"%j).get(k)) for j in range(1,7)] for k in ('lower','upper')])
lo=np.maximum(lo,np.degrees(limits['joint_min_rad']));hi=np.minimum(hi,np.degrees(limits['joint_max_rad']))
def geom(v):
 T=fk(np.radians(v));C=T@X;pts=(points-C[:3,3])@C[:3,:3];depth=pts[:,0];z=np.maximum(.01,depth)
 uv=np.column_stack((K['cx']-K['fx']*pts[:,1]/z,K['cy']-K['fy']*pts[:,2]/z))
 edge=np.array([uv[:,0].min(),w-1-uv[:,0].max(),uv[:,1].min(),h-1-uv[:,1].max()])
 clearance=1e3*((gripc@T[:3,:3].T+T[:3,3]-Y[:3,3])@n).min()
 return edge,float(1000*depth.min()),float(clearance),C,uv.mean(axis=0)
step=22*360/4096
def route(goal):
 here=qd.copy();seq=[];delta=goal-qd;expected=int(np.sum(np.floor(np.abs(delta)/step+.5)))
 for _ in range(expected+1):
  diff=goal-here
  if max(abs(diff))<=step/2:return seq,None
  opts=[];rejects=[]
  for j in range(6):
   if abs(diff[j])<=step/2:continue
   v=here.copy();sgn=int(np.sign(diff[j]));v[j]+=sgn*step
   if (v<lo).any() or (v>hi).any():rejects.append([j+1,'joint_limit']);continue
   samples=[geom(here+t*(v-here)) for t in (0.,.25,.5,.75,1.)]
   edge=min(s[0].min() for s in samples);depth=min(s[1] for s in samples);clear=min(s[2] for s in samples)
   if edge<20 or depth<120 or clear<20:rejects.append([j+1,'nominal_geometry',edge,depth,clear]);continue
   progress=(v-qd)@delta/max(1e-9,delta@delta);cost=sum((v-qd-progress*delta)**2)
   opts.append((cost,j,sgn*22,v,edge,depth,clear))
  if not opts:return seq,dict(reason='no nominal admissible one-axis continuation',at_q_deg=here.tolist(),rejections=rejects)
  _,j,words,here,edge,depth,clear=min(opts,key=lambda a:a[0]);seq.append(dict(joint=j+1,words=words,nominal_q_deg=here.tolist(),minimum_sampled_edge_px=float(edge),minimum_sampled_depth_mm=depth,minimum_sampled_clearance_mm=clear))
 return seq,dict(reason='step count guard')
specs=[
 ('J3_35_J5_pair',{2:35.},[4],None),('J3_45_J5_pair',{2:45.},[4],None),
 ('J3_35_pitch25',{2:35.},[0,1,3,4,5],[0,25,0]),
 ('J3_45_pitch25',{2:45.},[0,1,3,4,5],[0,25,0]),
 ('J3_35_pitch_minus25',{2:35.},[0,1,3,4,5],[0,-25,0]),
 ('J4_plus25_J5J6',{3:qd[3]+25},[4,5],None),
 ('J4_minus25_J5J6',{3:qd[3]-25},[4,5],None),
 ('J3_55_pitch25',{2:55.},[0,1,3,4,5],[0,25,0]),
]
specs=[s for s in specs if s[0]=='J4_plus25_J5J6']
rows=[];t0=time.monotonic()
for name,fixed,axes,rv in specs:
 if any(fixed[j]<=lo[j] or fixed[j]>=hi[j] for j in fixed):rows.append(dict(name=name,reason='fixed joint outside limits'));continue
 desired=None if rv is None else start[:3,:3]@metric.matrix(Rotation.from_rotvec(np.radians(rv)))
 def build(x):
  v=qd.copy();v[axes]=x
  for j,value in fixed.items():v[j]=value
  return v
 def residual(x):
  v=build(x);e,d,c,C,uv=geom(v)
  orient=np.zeros(3) if desired is None else np.degrees(metric.from_matrix(desired.T@C[:3,:3]).as_rotvec())/4
  return np.r_[orient,np.minimum(0,e-52)/5,min(0,d-155)/5,min(0,c-35)/5,(uv-np.array([(w-1)/2,(h-1)/2]))/40,(v-qd)*.008]
 fit=least_squares(residual,np.clip(qd[axes],lo[axes]+.1,hi[axes]-.1),bounds=(lo[axes]+.1,hi[axes]-.1),max_nfev=80)
 goal=build(fit.x);seq,failure=route(goal);e,d,c,C,_=geom(goal);angle=np.degrees(metric.from_matrix(start[:3,:3].T@C[:3,:3]).as_rotvec());dist=float(1000*np.linalg.norm(C[:3,3]-start[:3,3]))
 actual_goal=seq[-1]['nominal_q_deg'] if seq else qd.tolist();endC=geom(actual_goal)[3];endangle=np.degrees(metric.from_matrix(start[:3,:3].T@endC[:3,:3]).as_rotvec());enddist=float(1000*np.linalg.norm(endC[:3,3]-start[:3,3]))
 rows.append(dict(name=name,fixed_joint_targets_deg={str(j+1):v for j,v in fixed.items()},free_joints=[j+1 for j in axes],solve_nfev=fit.nfev,solve_status=int(fit.status),goal_q_deg=goal.tolist(),nominal_path_completed=failure is None,nominal_step_count=len(seq),minimum_monotone_steps_for_rounded_goal=int(sum(np.floor(np.abs(goal-qd)/step+.5))),endpoint_translation_mm=dist,endpoint_rotation_vector_camera_frame_deg=angle.tolist(),endpoint_angle_deg=float(np.linalg.norm(angle)),executed_rounding_endpoint_translation_mm=enddist,executed_rounding_endpoint_angle_deg=float(np.linalg.norm(endangle)),nominal_step_goal_q_deg=actual_goal,endpoint_min_edge_px=float(e.min()),endpoint_min_depth_mm=d,endpoint_min_clearance_mm=c,path=seq,failure=failure,priority_extent_met=failure is None and (enddist>=80 or np.linalg.norm(endangle)>=20)))
 print(name,rows[-1]['nominal_path_completed'],len(seq),round(enddist,2),round(float(np.linalg.norm(endangle)),2),flush=True)
out=dict(source_station=str(P),source_geometry=str(F),source_stamp_ns=g['source_stamp_ns'],start_q_deg=qd.tolist(),source_sha256={str(p):sha(p) for p in [F,P/'terminal.json',P/'robot_description.urdf',M/'gen5_fixed_board_followthrough_chBsdaby/limits.json',Path(metric.__file__),Path(__file__)]},solves=len(specs),maximum_solves=10,wall_seconds=time.monotonic()-t0,scope='Nominal offline geometry only. Finite 8 local solves; paths use one-axis 22-word increments and 5 nominal samples per edge. Not a continuous or feedback uncertainty proof; live original checks remain mandatory. No FK, K, X or guard modifications.',nominal_limits=dict(plane_clearance_mm=20,full_board_margin_px=20,board_depth_mm=120),candidates=rows)
with (O/'selected_axis_results.json').open('x') as f:json.dump(out,f,indent=2,allow_nan=False,default=lambda v:v.item() if isinstance(v,np.generic) else str(v))
