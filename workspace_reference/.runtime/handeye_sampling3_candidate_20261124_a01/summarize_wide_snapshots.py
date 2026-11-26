"""Read-only provisional end-point metrics; does not replace multi-frame stations."""
import hashlib,json,math,sys
from pathlib import Path
import numpy as np
root,output=map(Path,sys.argv[1:])
m=root.parent
read=lambda p:json.loads(p.read_bytes())
digest=lambda p:hashlib.sha256(p.read_bytes()).hexdigest()
angle=lambda r:float(np.degrees(np.arccos(np.clip((np.trace(r)-1)/2,-1,1))))
anchor=m/'gen5_current_board_return_elbow_20261123T034611756192Z_s03_j2'
g0=read(next(anchor.glob('*_post_hold_geometry.json')))
X18=np.asarray(read(m/'gen5_camera_arm_parameters_review_20261122_a01/handeye/results.json')['results']['archived18_bounded']['X_tool_camera_link'])
center=np.array([.09,.0675,0,1.]);grid=np.array([[x,y,0,1] for x in [0,.09,.18] for y in [0,.0675,.135]])
def comparison(a,b,X=None):
    P0,P1=np.asarray(a['T_camera_board']),np.asarray(b['T_camera_board'])
    C0=np.asarray(a['T_base_tool'])@(np.asarray(a['T_tool_camera']) if X is None else X)
    C1=np.asarray(b['T_base_tool'])@(np.asarray(b['T_tool_camera']) if X is None else X)
    A=P0@np.linalg.inv(P1);B=np.linalg.solve(C0,C1)
    Y0=C0@P0;Y1=C1@P1
    normal=Y0[:3,2]
    return {'rgb_angle_deg':angle(A[:3,:3]),'fk_angle_deg':angle(B[:3,:3]),'angle_magnitude_difference_deg':angle(A[:3,:3])-angle(B[:3,:3]),'rotation_residual_deg':angle(A[:3,:3].T@B[:3,:3]),'center_shift_mm':float(np.linalg.norm((Y1-Y0)@center)*1000),'max_normal_witness_mm':float(np.max(abs(((Y1-Y0)@grid.T)[:3].T@normal))*1000)}
paths=[root/'step_01_result.json']+sum([sorted((root/('stage_'+s)).glob('result_*.json')) for s in ('10','20','35')],[])
rows=[]
for record in paths:
    row=read(record);p=Path(row['path']);term=row['terminal']
    if term.get('status')!='completed':continue
    bpath=p/'baseline_geometry.json';epath=next(p.glob('*_post_hold_geometry.json'))
    a,b=read(bpath),read(epath)
    n=read(p/'proposal.json')['joint']
    rows.append({'record':str(record),'source':str(p),'edited_joint':n,'q_deg':np.degrees(b['accepted_positions_rad'][:6]).tolist(),'actual_delta_deg':np.degrees(np.array(b['accepted_positions_rad'][:6])-a['accepted_positions_rad'][:6]).tolist(),'baseline_sha256':digest(bpath),'post_hold_sha256':digest(epath),'within_step':comparison(a,b),'from_start':comparison(g0,b),'from_start_archived_refit18':comparison(g0,b,X18)})
report={'scope':'Single saved qualified snapshot at each settled endpoint; multi-frame uncertainty not estimated here','reference':str(anchor),'steps':rows}
with output.open('x') as f:json.dump(report,f,indent=2,allow_nan=False)
print(json.dumps(rows[-1] if rows else {}),flush=True)
