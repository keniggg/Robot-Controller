"""Frozen effective8 replay of original camera-plane witnesses; no fitting/devices."""
import os,sys,ast,json,hashlib,time
from pathlib import Path
os.environ['OPENBLAS_NUM_THREADS']='1';os.environ['OMP_NUM_THREADS']='1'
import numpy as np
P=Path(__file__).resolve().parent;R=P.parents[1]
M=Path('/home/zhuyupei/ssd_data/实验记录/Robot-Controller/maintenance')
sha=lambda p:hashlib.sha256(Path(p).read_bytes()).hexdigest()
read=lambda p:json.loads(Path(p).read_text())
def save(p,d):
 with Path(p).open('x') as f:json.dump(d,f,indent=2,ensure_ascii=False,allow_nan=False)
def offline(event,args):
 if event in ('socket.connect','socket.bind','socket.sendto'):raise RuntimeError('offline only')
sys.addaudithook(offline)
original=M/'gen36_offline_resume_20261121_a02/refit_canonical_board.py'
assert sha(original)=='207d665f641af73dd4844552ffae1fb9fbc0e74613ec9d83a0d7a4bccd75b8b3'
frozen=R/'.runtime/handeye_effective_model8_20261124_a01/result/candidate_frozen.json'
assert sha(frozen)=='1af8082209e221409818ba6de9c44176b90a8b94cf26d448dcf54518f59b59af'
c=read(frozen);src=original.read_text().splitlines(True);selected=''.join(src[:41]+src[49:84])
assert not any(isinstance(n,ast.Call) and isinstance(n.func,ast.Name) and n.func.id=='least_squares' for n in ast.walk(ast.parse(selected)))
ns={};exec(compile(selected,str(original),'exec'),ns)
X0=ns['X0'];metric=ns['metric'];X=np.array(c['X_tool_camera_link']);off=np.array(c['effective_offsets_deg'])
z=np.r_[(X[:3,3]-X0[:3,3])*1000,np.degrees(metric.from_matrix(X[:3,:3]@X0[:3,:3].T).as_rotvec()),off[1:5]]
actual,offset=ns['matrices'](z);np.testing.assert_allclose(actual,X,atol=1e-12,rtol=0);np.testing.assert_allclose(np.degrees(offset),off,atol=1e-12,rtol=0)
baseline=ns['score'](np.zeros(10));result=ns['score'](z)
prior=read(M/'gen36_offline_resume_20261121_a02/canonical_refit_results.json')['results']['unchanged']['regression']
for k,v in baseline.items():np.testing.assert_allclose(v['per_frame_mm'],prior[k]['per_frame_mm'],atol=1e-6,rtol=0)
sources=dict(ns['sources']);sources.update({str(p):sha(p) for p in [original,frozen,Path(__file__)]})
save(P/'grasp_six_case_replay.json',{'scope':'Original immutable camera-space planes and footprint, both X and effective joint offsets changed only in offline FK. No refit/segmentation/online control.','candidate_sha256':sha(frozen),'z10':z.tolist(),'baseline_parity':True,'baseline':baseline,'effective8':result,'sources':sources,'physical_commands':0,'candidate_deployed':False,'gen5':'pending exact feedback reconstruction; X-only conjugation forbidden for effective offsets'})
print(json.dumps({n:{k:[v['passes_7mm'],v['count'],round(v['max_mm'],6)] for k,v in r.items()} for n,r in [('baseline',baseline),('effective8',result)]}),flush=True)
