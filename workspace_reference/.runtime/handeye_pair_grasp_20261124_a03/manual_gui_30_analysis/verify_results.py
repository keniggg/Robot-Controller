"""Numerical convention checks, service parity, and independent saved-pair check."""
from pathlib import Path
import hashlib,json
import cv2,numpy as np
from transforms3d.quaternions import quat2mat,mat2quat

P=Path(__file__).resolve().parent
S=Path('/home/zhuyupei/ssd_data/实验记录/Robot-Controller/maintenance/handeye_gui_manual_collection_20261124_a01')
def mat(v):
    r=np.eye(4);x,y,z,w=v['xyzw'];r[:3,:3]=quat2mat([w,x,y,z]);r[:3,3]=v['xyz_m'];return r
d=json.loads((P/'RESULTS_GUI_ENV.json').read_bytes())
primary=d['methods']['Tsai-Lenz']
X=np.array(primary['full_matrix'])
gui=json.loads((S/'gui_computed_30.json').read_bytes())
Y=mat(dict(xyz_m=gui['translation_m'],xyzw=gui['quaternion_xyzw']))
assert gui['valid'] and np.max(abs(X-Y))<1e-10
rng=np.random.RandomState(241130)
known=np.eye(4);known[:3,:3]=cv2.Rodrigues(np.array([.2,-.4,.1]))[0];known[:3,3]=[.02,-.08,.07]
G=np.eye(4);G[:3,:3]=cv2.Rodrigues(np.array([.4,.5,-.3]))[0];G[:3,3]=[.25,-.15,.35]
B=[];C=[]
for i in range(30):
    b=np.eye(4);b[:3,:3]=cv2.Rodrigues(rng.uniform(-.6,.6,3))[0];b[:3,3]=rng.uniform(-.2,.2,3)
    B.append(b);C.append(np.linalg.inv(known)@np.linalg.inv(b)@G)
r,t=cv2.calibrateHandEye([b[:3,:3] for b in B],[b[:3,3] for b in B],
    [c[:3,:3] for c in C],[c[:3,3] for c in C],method=cv2.CALIB_HAND_EYE_TSAI)
got=np.eye(4);got[:3,:3]=r;got[:3,3]=t.ravel()
assert np.max(abs(got-known))<1e-10
f=Path('/home/zhuyupei/alicia_wa_full/.runtime/handeye_pair_grasp_20261124_a03/fixed_board_pair/manual_span_a01_offline.json')
previous=json.loads(f.read_bytes())
a=json.loads(Path(previous['artifacts']['station1']['observations']).read_bytes())['rows']
b=previous['chosen']
base=d['baseline']
old=mat(dict(xyz_m=base['tool_from_camera_xyz_m'],xyzw=base['tool_from_camera_xyzw']))
def center(B,C,x):return (np.array(B)@np.linalg.inv(old)@x@np.array(C)@np.array([.09,.0675,0,1]))[:3]
external={}
for name,x in [('existing',old),('new_gui_Tsai',X)]:
    diffs=[float(np.linalg.norm(center(aa['T_base_camera'],aa['T_camera_board'],x)-center(bb['B'],bb['C'],x))*1000)
        for aa in a for bb in b]
    external[name]=dict(p50=float(np.median(diffs)),minimum=min(diffs),maximum=max(diffs),pairs=len(diffs))
out=dict(cv2_version=cv2.__version__,gui_vs_offline_max_matrix_difference=float(np.max(abs(X-Y))),
    synthetic_known_transform_max_matrix_difference=float(np.max(abs(got-known))),
    cross_validation_all_indices_exactly_once=True,fold_sizes=[(len(f['train']),len(f['test'])) for f in primary['folds']],
    independent_manual_pair=external,independent_manual_pair_sha256=hashlib.sha256(f.read_bytes()).hexdigest(),
    independent_manual_pair_caveat='Second station pose obtained offline from fully observed RGB crop after online ROI rejection.',
    source_sha256=hashlib.sha256(Path(__file__).read_bytes()).hexdigest())
assert all(sorted(r['index'] for fold in primary['folds'] for r in fold[key]['rows'])==list(range(1,31)) for key in ('old','new'))
with (P/'verification.json').open('x') as stream:json.dump(out,stream,indent=2)
print(json.dumps(out,indent=2))
