"""Freeze RGB correspondences, then replay four camera poses at the exact image stamps."""
from pathlib import Path
from bisect import bisect_left
import hashlib,json,socket
import numpy as np
import rosbag,yaml
from tf.transformations import quaternion_matrix
from alicia_flexible_grasp.robot.observation_path_guard import SerialUrdfFk

def offline(*a,**k): raise AssertionError("archive only")
socket.socket.connect=socket.socket.connect_ex=offline
here=Path(__file__).resolve().parent;frames=json.loads((here/'frames.json').read_text())
w=here.parents[2]/'.worktrees/protocol-v3-upgrade'; rid='20261124T070837.039727Z_84bbbd4570ae41a4a78f76cc45b73162'
r=Path('/home/zhuyupei/ssd_data/实验记录/Robot-Controller'); pair=r/'maintenance/handeye_pair_deployment_20261124_a01';old=json.loads((pair/'parameters.before.json').read_text());receipt=json.loads((pair/'DEPLOYMENT_COMPLETED.json').read_text())
m=w/'.runtime/candidate_models/current_assembly_20261124_a01'
urdf={'new':(m/'current_assembly_effective78.urdf').read_text(),'old':old['/robot_description']}
assert hashlib.sha256(urdf['new'].encode()).hexdigest()==receipt['model_sha256']
assert hashlib.sha256((m/'current_assembly_effective78_eye_on_hand.yaml').read_bytes()).hexdigest()==receipt['handeye_sha256']
eye={'new':yaml.safe_load((m/'handeye_config.yaml').read_text())['handeye'],'old':old['/handeye']}
def flange(cfg): mat=quaternion_matrix(cfg['rotation_xyzw']);mat[:3,3]=cfg['translation_xyz'];return mat
eyes={k:flange(v) for k,v in eye.items()}
opt=np.eye(4);opt[:3,:3]=[[0,0,1],[-1,0,0],[0,-1,0]]
names=tuple('Joint%d'%i for i in range(1,7)); models={k:SerialUrdfFk(v,names) for k,v in urdf.items()}
j={}
with rosbag.Bag(str(r/'grasp_records'/rid/'keyframes.bag')) as bag:
 for _,msg,_ in bag.read_messages(topics=['/joint_states']):
  q=dict(zip(msg.name,msg.position))
  if all(n in q for n in names):j[msg.header.stamp.to_nsec()]=np.array([q[n] for n in names])
st=sorted(j);pos={};checks=[]
for f in frames:
 t=f['stamp_ns'];idx=bisect_left(st,t);a,b=st[idx-1:idx+1]
 assert a<=t<=b and b-a<200000000
 q=j[a]+(j[b]-j[a])*((t-a)/(b-a));pos[f['i']]={(l,k):v(q)@eyes[k]@opt for l,v in models.items() for k in eyes}
 err=np.max(np.abs(pos[f['i']]['new','new']-np.array(f['T_base_optical'])))
 assert err<1e-6,(t,err)
 checks.append(dict(i=f['i'],stamp_ns=t,joint_bracket_ns=b-a,q=q.tolist(),tf_max_abs=err))
data=json.loads((here/'matches.json').read_text());out={}
K=np.array([[f['fx'],0,f['cx']],[0,f['fy'],f['cy']],[0,0,1.]])
Ki=np.linalg.inv(K)
def epipolar(T,A,B):
 t=T[:3,3];sk=np.array([[0,-t[2],t[1]],[t[2],0,-t[0]],[-t[1],t[0],0]])
 F=Ki.T@sk@T[:3,:3]@Ki;line=np.c_[A,np.ones(len(A))]@F.T
 return (np.c_[B,np.ones(len(B))]*line).sum(1)/np.linalg.norm(line[:,:2],axis=1)
for label,(i,j) in [(s,tuple(map(int,s.split('-')))) for s in data]:
    uv=np.array(data[label]['target']['source']);dest=np.array(data[label]['target']['destination'])
    row={}
    for k in pos[i]:
        T=np.linalg.inv(pos[j][k])@pos[i][k]
        d=epipolar(T,uv,dest)
        row['_'.join(k)]={'signed_px':[float(x) for x in d],'p50_abs_px':float(np.median(np.abs(d))),
             'station_translation_mm':float(np.linalg.norm(T[:3,3])*1000),
             'station_rotation_deg':float(np.degrees(np.arccos(np.clip((np.trace(T[:3,:3])-1)/2,-1,1))))}
    out[label]=row
stats={k:[float(x) for x in np.percentile([v[k]['p50_abs_px'] for v in out.values()],[0,50,100])] for k in list(out.values())[0]}
print(stats);print('tf per frame',[(r['joint_bracket_ns'],r['tf_max_abs']) for r in checks])
(here/'four_controls.json').write_text(json.dumps(dict(label_order='URDF_eye',correspondences_sha256=hashlib.sha256((here/'matches.json').read_bytes()).hexdigest(),summary=stats,frames=checks,per_pair=out,matrices={str(i):{'_'.join(k):v.tolist() for k,v in vv.items()} for i,vv in pos.items()}),indent=2)+'\n')
