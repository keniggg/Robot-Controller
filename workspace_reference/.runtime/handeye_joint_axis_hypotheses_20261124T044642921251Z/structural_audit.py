"""Noise-free observability controls; all synthetic poses explicitly labelled."""
import ast,hashlib,json,math,os,sys
from pathlib import Path
import xml.etree.ElementTree as ET
os.environ['OPENBLAS_NUM_THREADS']='1';os.environ['OMP_NUM_THREADS']='1'
import numpy as np
from scipy.spatial.transform import Rotation
P=Path(__file__).resolve().parent
W=Path('/home/zhuyupei/alicia_wa_full/.worktrees/protocol-v3-upgrade')
M=Path('/home/zhuyupei/ssd_data/实验记录/Robot-Controller/maintenance')
park=Path('/home/zhuyupei/alicia_wa_full/.runtime/handeye_park_preparation_20261124T035758092248Z')
metric=W/'.runtime/audit_joint_metric_identifiability.py'
urdf=W/'.runtime/candidate_models/expanded_metric_20260929/alicia_expanded_metric_candidate.urdf'
sha=lambda p:hashlib.sha256(Path(p).read_bytes()).hexdigest()
read=lambda p:json.loads(Path(p).read_text())
def offline(event,args):
 if event in ('socket.connect','socket.bind','socket.sendto','subprocess.Popen','os.system'):raise RuntimeError('offline only')
sys.addaudithook(offline)
assert sha(metric)=='8e1d5b534d71d5f11d2c0599c0f76f0f24c58ab8ab7111906714f59d36a21524'
assert sha(urdf)=='7812d6b69e854ed9f37b4e3cbd813ecd53dab3504065b2d04d287abc6fd852e0'
env=dict(np=np,math=math,ET=ET,hashlib=hashlib,Rotation=Rotation)
names={'matrix','from_matrix','rotation_mean','rotation','MetricFk'}
nodes=[n for n in ast.parse(metric.read_text()).body if isinstance(n,(ast.FunctionDef,ast.ClassDef)) and n.name in names]
exec(compile(ast.Module(body=nodes,type_ignores=[]),str(metric),'exec'),env)
fk=env['MetricFk'](urdf.read_text());matrix=env['matrix'];from_matrix=env['from_matrix']
astmain=next(n for n in ast.parse((P/'analyze.py').read_text()).body if isinstance(n,ast.FunctionDef) and n.name=='main')
nodes=[n for n in astmain.body if isinstance(n,ast.FunctionDef) and n.name in ('residual','svd_info')]
scope=dict(env=env,fk=fk,np=np,matrix=matrix,from_matrix=from_matrix,Rotation=Rotation,math=math)
exec(compile(ast.Module(body=nodes,type_ignores=[]),str(P/'analyze.py'),'exec'),scope)
residual=scope['residual'];svd_info=scope['svd_info']
original=[r for r in read(park/'solver_inputs.json')['records'] if r['status']=='available' and r['group']=='board_20261124']
groups={'park30_actual_q':[r for r in original if r['role']=='training'],
        'current37_actual_q':original,
        'roll10_actual_q':[r for r in original if r['logical_id'].startswith('roll/')],
        'second10_actual_q':[r for r in original if r['logical_id'].startswith('second_axis/')]}
hist=[]
for i in range(1,36):
 p=next((M/('gen36_wide_board_20261121_c%02d'%i)).glob('*post_hold_geometry.json'))
 g=read(p);hist.append(dict(station=p.parent.name,q_rad=g['accepted_positions_rad'][:6]))
groups['historical_c01_c35_actual_q']=hist
qs=[np.asarray(r['q_rad']).copy() for r in groups['roll10_actual_q']]
pure=[]
for q in qs:
 qq=qs[0].copy();qq[5]=q[5];pure.append(dict(station='SYNTHETIC_ONLY_FIXED_UPSTREAM',q_rad=qq.tolist()))
groups['synthetic_roll_only_q6']=pure
x=np.asarray(read(park/'result/candidate_frozen.json')['X_tool_camera_link'])
result={}
for name,rr in groups.items():
 ideal=[dict(r,T_camera_board=np.linalg.inv(fk(np.asarray(r['q_rad']))@x).tolist()) for r in rr]
 audits=[]
 for step in (.001,.003):
  j=np.column_stack([(residual(ideal,x,np.eye(12)[i]*step)-residual(ideal,x,-np.eye(12)[i]*step))/(2*step) for i in range(12)])
  jx=j[:,:6];h23=j[:,7]-j[:,8];h5=j[:,10];h6=j[:,11]
  u,s,v=np.linalg.svd(jx,full_matrices=False);u=u[:,s>max(float(s[0])*1e-7,1e-6)]
  hyp={}
  for k,h in [('opposite23',h23),('J5',h5),('J6',h6)]:
   norm=float(np.linalg.norm(h));out=float(np.linalg.norm(h-u@(u.T@h)))
   hyp[k]=dict(column_norm=norm,outside_X_space_norm=out,outside_fraction=out/norm if norm>1e-6 else None)
  audits.append(dict(step=step,X_only=svd_info(jx),X_plus_opposite23=svd_info(np.column_stack([jx,h23])),
       X_plus_J5=svd_info(np.column_stack([jx,h5])),X_plus_both=svd_info(np.column_stack([jx,h23,h5])),
       original10=svd_info(np.column_stack([jx,j[:,7:11]])),original_plus_q6=svd_info(np.column_stack([jx,j[:,7:12]])),columns=hyp))
 result[name]=audits
with (P/'structural_noise_free_controls.json').open('x') as f:
 json.dump(dict(scope='Synthetic noiseless B=(A(q)X)^-1 only for local design rank; not real observations, never used to calibrate or validate physical performance.',
   q_sources='Actual frozen q except explicitly named synthetic_roll_only_q6, whose upstream q is fixed to its first pose.',
   X_source_sha256=sha(park/'result/candidate_frozen.json'),rank_tolerance='max(smax*1e-7,1e-6), same as original audit',
   fits=0,physical_commands=0,results=result),f,indent=2,allow_nan=False)
for name,rows in result.items():
 r=rows[0];print(name,{k:r[k]['rank'] for k in ['X_only','X_plus_opposite23','X_plus_J5','X_plus_both','original10','original_plus_q6']},r['columns'])
