"""Frozen-file geometry adapter. No ROS master, devices, image capture or actuation."""
import ast,hashlib,itertools,json,math,platform,sys
from copy import deepcopy
from pathlib import Path
import numpy as np
ROOT=Path('/home/zhuyupei/alicia_wa_full/.worktrees/protocol-v3-upgrade')
HERE=Path(__file__).resolve().parent
sys.path[:0]=[str(HERE/'sources'),str(ROOT/'src/alicia_flexible_grasp_supervisor/src'),str(ROOT/'devel/lib/python3/dist-packages'),'/home/zhuyupei/alicia_wa_full/devel/lib/python3/dist-packages','/opt/ros/noetic/lib/python3/dist-packages']
from joint_contract import SingleAxisContract
import bounded_board_centering as board
from alicia_flexible_grasp.robot.observation_path_guard import SerialUrdfFk
from alicia_flexible_grasp.grasp.gripper_geometry import GripperGeometry,_box_corners,_stage_boxes
TRACKER=ROOT/'src/real-arm/alicia_d_calibration/scripts/charuco_tracker.py'
tree=ast.parse(TRACKER.read_text());selected=[n for n in tree.body if isinstance(n,(ast.FunctionDef,ast.ClassDef)) and n.name in ('runtime_color_model_evidence','RuntimeColorModel')]
assert len(selected)==2
ns=dict(np=np,json=json,hashlib=hashlib,deepcopy=deepcopy)
exec(compile(ast.Module(body=selected,type_ignores=[]),str(TRACKER),'exec'),ns)
read=lambda p:json.loads(Path(p).read_bytes())
sha=lambda p:hashlib.sha256(Path(p).read_bytes()).hexdigest()
BASELINE=Path('/home/zhuyupei/ssd_data/实验记录/Robot-Controller/maintenance/gen5_current_board_return_elbow_20261123T034611756192Z_s03_j2')
STEP=22*2*math.pi/4096
SIGNS=np.array(list(itertools.product([0.,1.],repeat=6)))

def closed_step(path):
 path=Path(path).resolve();term=read(path/'terminal.json');summ=read(path/'archive_writer_summary.json')
 if term.get('status')!='completed' or term.get('commands_published')!=1 or term.get('execute') is not True:raise ValueError('INPUT_NOT_COMPLETED_SINGLE_COMMAND_STEP')
 for a in [term.get('archive_writer',{}),summ]:
  if a.get('archive_complete') is not True or a.get('accepted')!=a.get('written') or any(a.get(k)!=0 for k in ['failed','rejected','pending','inflight','retained_failed_payloads']):raise ValueError('INPUT_ARCHIVE_INCOMPLETE')
 files=list(path.glob('*_post_hold_geometry.json'))
 if len(files)!=1:raise ValueError('INPUT_REQUIRES_ONE_POST_HOLD_GEOMETRY')
 g=read(files[0]);events=[json.loads(v) for v in (path/'events.jsonl').read_text().splitlines()]
 cmds=[e for e in events if e.get('event')=='command'];posts=[e for e in events if e.get('event')=='post_hold_observation']
 if len(cmds)!=1 or len(posts)!=1 or posts[0].get('source_stamp_ns')!=g.get('source_stamp_ns'):raise ValueError('INPUT_COMMAND_POST_HOLD_BINDING_INVALID')
 holds=[e for e in events if e.get('event')=='extended_stationary_hold' and e.get('label')==cmds[0].get('label')]
 if len(holds)!=1 or holds[0].get('hold_duration_sec')!=20.:raise ValueError('INPUT_REQUIRES_RECORDED_EXTENDED_HOLD')
 return path,g,cmds[0],holds[0],files[0]

class Geometry:
 def __init__(self,path,guard,history=()):
  self.guard=guard;self.path,g,cmd,hold,gfile=closed_step(path);self.g=g
  self.q0=np.array(g['accepted_positions_rad'],dtype=float);self.ref=np.array(cmd['target_rad'],dtype=float)
  self.epoch=hold['stationary']['epoch_ns'];assert type(self.epoch)is int and self.epoch>0
  assert board.words(self.ref)==cmd['expected_wire_words']
  assert max(abs(np.array(hold['stationary']['accepted_positions_rad'])-self.q0[:6]))<=math.radians(.15)
  self.fk=SerialUrdfFk((self.path/'robot_description.urdf').read_text(),['Joint%d'%i for i in range(1,7)])
  assert self.fk.model_sha256=='7812d6b69e854ed9f37b4e3cbd813ecd53dab3504065b2d04d287abc6fd852e0'
  assert np.max(np.abs(self.fk(self.q0[:6])-np.array(g['T_base_tool'])))<1e-10
  self.model=ns['RuntimeColorModel'](ns['runtime_color_model_evidence'](g['camera_parameters'],'camera_link','/supervisor/camera/color/image_raw'))
  assert self.model.fingerprint==g['quality']['camera_model_fingerprint']
  quality=g['quality'];assert quality['pose_ok'] and quality['charuco_count']>=35 and quality['edge_clearance_px']>=20 and quality['reprojection_rms_px']<=1.5
  self.X,self.Y=np.array(g['T_tool_camera']),np.array(g['T_base_board']);self.geo=dict(q=self.q0,X=self.X,Y=self.Y,model=self.model)
  self.grip=GripperGeometry(.05,.002,np.array([.0434,.0286,.06]),np.array([.1175,.155,.0774]),.003)
  limits=read(HERE/'limits.json');self.lo=np.maximum(self.fk.limits[:,0],limits['joint_min_rad']);self.hi=np.minimum(self.fk.limits[:,1],limits['joint_max_rad'])
  origin_file=next(BASELINE.glob('*_post_hold_geometry.json'));self.origin=np.array(read(origin_file)['accepted_positions_rad'])[:6]
  self.goal=np.radians(read(HERE/'planned_view_stations.json')['camera_rotation_targets_deg']['35']['q_deg'])
  self.baseline_rotation=(self.fk(self.origin)@self.X)[:3,:3]
  self.world=(self.Y@np.array([[0,0,0,1],[.18,0,0,1],[.18,.135,0,1],[0,.135,0,1],[.09,.0675,0,1]]).T).T[:,:3]
  self.K=self.model.evidence['color_intrinsics'];assert self.K['model']=='none'
  self.local=np.concatenate([_box_corners(c,np.eye(3),size) for opening in sorted(set([self.q0[6],self.ref[6]])) for _,c,size in _stage_boxes(np.eye(4),self.grip,opening,'y','z')])
  self.normal=self.Y[:3,2].copy();self.normal*=1 if self.normal[2]>=0 else -1;self.offset=-self.normal@self.Y[:3,3]
  box=[self.q0[:6],self.origin,self.goal];paths=[gfile,origin_file,self.path/'terminal.json',self.path/'archive_writer_summary.json',self.path/'events.jsonl',self.path/'robot_description.urdf']
  for p in history:
   hp,hg,_,_,hf=closed_step(p);box.append(np.array(hg['accepted_positions_rad'])[:6]);paths.extend([hf,hp/'terminal.json',hp/'archive_writer_summary.json',hp/'events.jsonl'])
  self.boxlo=np.min(box,axis=0);self.boxhi=np.max(box,axis=0);self.input_hashes={str(p):sha(p) for p in paths}
  for q in [self.q0[:6],self.goal,(self.q0[:6]+self.goal)/2]:assert np.max(np.abs(self.fk_batch([q])[0]-self.fk(q)))<1e-12
 def state(self,s):
  q=self.q0.copy();ref=self.ref.copy();q[:6]+=np.array(s)*STEP;ref[:6]+=np.array(s)*STEP;return q,ref
 def fk_batch(self,Q):
  Q=np.asarray(Q);T=np.broadcast_to(np.eye(4),(len(Q),4,4)).copy()
  for origin,index,axis in self.fk.chain:
   T=T@origin
   if index is not None:
    x,y,z=axis;S=np.array([[0.,-z,y],[z,0.,-x],[-y,x,0.]]);a=Q[:,index]
    R=np.eye(3)+np.sin(a)[:,None,None]*S+(1-np.cos(a))[:,None,None]*(S@S);T[:,:3,:3]=T[:,:3,:3]@R
  return T
 def stats(self,q):
  C=self.fk(q[:6])@self.X;pc=(self.world-C[:3,3])@C[:3,:3];K=self.K
  px=np.column_stack((-K['fx']*pc[:,1]/pc[:,0]+K['cx'],-K['fy']*pc[:,2]/pc[:,0]+K['cy']))
  edge=min(px[:4,0].min(),px[:4,1].min(),K['width']-1-px[:4,0].max(),K['height']-1-px[:4,1].max())
  R=self.baseline_rotation.T@C[:3,:3];ang=np.degrees(np.arccos(np.clip((np.trace(R)-1)/2,-1,1)))
  return dict(nominal_full_board_edge_px=float(edge),nominal_min_depth_m=float(pc[:4,0].min()),nominal_center_depth_m=float(pc[4,0]),nominal_center_pixel=px[4].tolist(),fk_camera_angle_from_route_baseline_deg=float(ang))
 def domain(self,q):
  excess=np.maximum(self.boxlo-q[:6],0)+np.maximum(q[:6]-self.boxhi,0)
  return bool(np.sum(excess)<=2*STEP+1e-12 and np.all(q[:6]>=self.lo) and np.all(q[:6]<=self.hi))
 def contract(self,q,ref,j,d):
  inc=np.zeros(6,dtype=int);inc[j]=22*d;c=SingleAxisContract(q,ref,self.epoch,inc);return c,c.targets[0]
 def screen(self,s,j,d):
  self.guard();q,ref=self.state(s)
  try:
   c,t=self.contract(q,ref,j,d);lower,upper,_=c.rectangle(q,t,ref,j);bl=np.minimum.reduce([q[:6],ref[:6],t[:6]]);bu=np.maximum.reduce([q[:6],ref[:6],t[:6]])
   if np.any(lower<self.lo) or np.any(upper>self.hi) or np.any(bl<self.lo) or np.any(bu>self.hi):return None
   Q=np.r_[lower+SIGNS*(upper-lower),bl+SIGNS*(bu-bl)];T=self.fk_batch(Q);C=T@self.X
   pc=np.einsum('npi,nij->npj',self.world[None,:,:]-C[:,None,:3,3],C[:,:3,:3]);dep=pc[:,:4,0].min();K=self.K
   px=-K['fx']*pc[:,:4,1]/pc[:,:4,0]+K['cx'];py=-K['fy']*pc[:,:4,2]/pc[:,:4,0]+K['cy'];edge=min(px.min(),py.min(),K['width']-1-px.max(),K['height']-1-py.max())
   cad=self.local[None,:,:]@np.transpose(T[:,:3,:3],(0,2,1))+T[:,None,:3,3];clear=(cad@self.normal+self.offset).min()
   if edge<24. or dep<.12 or clear<.02:return None
   return dict(sampled_edge_px=float(edge),sampled_depth_m=float(dep),sampled_plane_m=float(clear),method='finite vertices of physical and nominal boxes; ranking only, not a continuous certificate')
  except (ValueError,RuntimeError):return None
 def prove_first(self,j,d):
  self.guard();c,t=self.contract(self.q0,self.ref,j,d)
  proof,batch=board.prove_board_path(self.fk,self.grip,c,j,self.q0,t,self.ref,self.geo,self.lo,self.hi,_box_corners,_stage_boxes,self.guard,valid_state=None,minimum_plane_clearance_m=.02)
  return proof,batch,t
