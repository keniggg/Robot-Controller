from pathlib import Path
import json,numpy as np,itertools,hashlib,yaml
from scipy.spatial.transform import Rotation
from alicia_flexible_grasp.robot.observation_path_guard import SerialUrdfFk
from alicia_flexible_grasp.robot.observation_arrival_reserve import arrival_reserve_from_source
from alicia_grasp_modes.observe_return_visual import missing_side_view_gain
p=next(Path('/home/zhuyupei/ssd_data/实验记录/Robot-Controller/maintenance').glob('handeye_pair_grasp_20261124T062039*/observation_request_208_audit.json'));j=json.loads(p.read_text());g=j['replay_geometry'];o=j['observation_failure_diagnostics'];ctx=o['source']['captured_audit'];a=o['joint_space_fk_search']['audit']
m=Path('/home/zhuyupei/alicia_wa_full/.worktrees/protocol-v3-upgrade/.runtime/candidate_models/current_assembly_20261124_a01')
fk=SerialUrdfFk(next(m.glob('*.urdf')).read_text(),['Joint%d'%i for i in range(1,7)])
h=yaml.safe_load(next(m.glob('*eye_on_hand.yaml')).read_text())['transformation'];X=np.eye(4);X[:3,:3]=Rotation.from_quat([h[k] for k in ['qx','qy','qz','qw']]).as_dcm();X[:3,3]=[h[k] for k in ['x','y','z']]
c=np.array(g['obb_center_base_m']);corn=c+(np.array(list(itertools.product((-.5,.5),repeat=3)))*np.array(g['obb_size_xyz_m']))@np.array(g['R_base_obb']).T
ref=ctx['arrival_projection'];raw=json.loads(ref['reference_binding']);foot=np.array(raw['reference_support_footprint_base']);plane=np.array(raw['reference_support_plane_base'])[:3];plane/=np.linalg.norm(plane);prism=np.vstack([foot,foot+ref['measured_height_m']*plane]);assert hashlib.sha256(prism.tobytes()).hexdigest()==ref['prism_sha256']
assert hashlib.sha256(corn.tobytes()).hexdigest()==ctx['conservative_target_corners_sha256']
src={'corners_base':corn,'arrival_projection':{'prism_base':prism},'tool_from_camera':X,'camera':ctx['camera_parameters'],'view_limits':ctx['view_limits']}
errors=[.03576699039394282]*6;bor=arrival_reserve_from_source(fk,errors,src);k=src['camera'];marg=24.;lo,hi=np.array(a['proposal_joint_limits_rad']).T
from scipy.optimize import minimize
from time import monotonic
rng=np.random.RandomState(10)
points=np.vstack([corn,prism])
limits=src['view_limits']['effective_visibility_limits']
N=np.array([[1,0,0],[-1,0,0],[(k['cx']-marg)/k['fx'],-1,0],[(k['width']-1-marg-k['cx'])/k['fx'],1,0],[(k['cy']-marg)/k['fy'],0,-1],[(k['height']-1-marg-k['cy'])/k['fy'],0,1]])
b=np.array([-.07,.5,0,0,0,0])
gaps=j['observe_return']['measured_missing_sides']
best={}
seeds={}
tot=0
def constraint(cam):
 xyz=(points-cam[:3,3])@cam[:3,:3]
 return (xyz@N.T+b).min(axis=0)
def kinem(q,jac=False):
 T=np.eye(4);coords=[];axes=[]
 for origin,i,ax in fk.chain:
  T=T@origin
  if i is not None:
   if jac:coords.append(T[:3,3].copy());axes.append(T[:3,:3]@ax)
   T[:3,:3]=T[:3,:3]@Rotation.from_rotvec(q[i]*ax).as_dcm()
 return T@X,np.array(coords),np.array(axes)
for n in range(16):
 q=lo+(hi-lo)*rng.uniform(size=(8192,6));t=np.broadcast_to(np.eye(4),(len(q),4,4)).copy()
 for T,i,ax in fk.chain:
  t=t@T
  if i is not None:t[:,:3,:3]=t[:,:3,:3]@Rotation.from_rotvec(q[:,i:i+1]*ax).as_dcm()
 cam=t@X
 xyz=(corn-cam[:,None,:3,3])@cam[:,:3,:3]
 clearance=(xyz@N.T+b).min(axis=(1,2))
 for gi,gap in enumerate(gaps):
  jaw=-np.array(gap['jaw_axis_base']);pnt=np.array(gap['target_center_base_m'])+gap['whole_obb_width_m']/2*jaw
  vec=cam[:,:3,3]-pnt
  proj=vec@jaw/np.linalg.norm(vec,axis=1)
  for tag,wt in enumerate([1.,5.,20.]):
   score=proj+np.minimum(0,clearance)*wt
   key=(gi,tag)
   inds=np.argsort(score)[-6:]
   seeds[key]=sorted(seeds.get(key,[])+[(score[i],q[i].tolist()) for i in inds],reverse=True)[:6]
for gi in [8,5,7,6,4,3,2,0,1]:
 gap=gaps[gi];jaw=-np.array(gap['jaw_axis_base']);pnt=np.array(gap['target_center_base_m'])+gap['whole_obb_width_m']/2*jaw
 startq=np.array(a['current_joint_positions']);seedrows=[startq]
 for tag in (0,1,2):
  for _,qs in seeds[gi,tag]:
   if not any(np.linalg.norm(x-qs)<.75 for x in seedrows):seedrows.append(np.array(qs))
 top=None
 for qi in seedrows:
  last=[None,None]
  def eval_all(q):
   if last[0] is not None and np.array_equal(q,last[0]):return last[1]
   cam,orig,axes=kinem(q,True)
   vals=(points-cam[:3,3])@cam[:3,:3]@N.T+b
   mins=np.argmin(vals,axis=0)
   cons=vals[mins,np.arange(6)]
   worlds=cam[:3,:3]@N.T
   deriv= -np.einsum('ijk,ik->ij',np.cross(axes[None,:,:],(points[mins,None,:]-orig)),worlds.T)
   v=cam[:3,3]-pnt;vn=v/np.linalg.norm(v);proj=vn@jaw
   gp=np.cross(axes,cam[:3,3]-orig)@((jaw-vn*proj)/np.linalg.norm(v))
   last[:]=[q.copy(),(-proj,-gp,cons,deriv)]
   return last[1]
  res=minimize(lambda q:eval_all(q)[0],qi,jac=lambda q:eval_all(q)[1],constraints=[dict(type='ineq',fun=lambda q:eval_all(q)[2],jac=lambda q:eval_all(q)[3])],method='SLSQP',bounds=list(zip(lo,hi)),options=dict(maxiter=80,ftol=1e-10));tot+=1
  if min(eval_all(res.x)[2])<-1e-5:continue
  cam=kinem(res.x)[0]
  gain=gap['positive_measured_height_m']*(-res.fun)
  if top is None or gain>top[0]:top=(gain,res.x.tolist(),min(eval_all(res.x)[2]),res.success)
 print('gap',gi,'starts',len(seedrows),'best_finite_plane_m',top,flush=True)
 best[gi]=top
print('total',tot)
