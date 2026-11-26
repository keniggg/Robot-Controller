"""Offline choose an originally admissible step that permits another J3 step.

The second step is a nominal lookahead only, never executable permission.
Both use the original continuous full-response box, with thresholds intact.
"""
import json
import math
from pathlib import Path
import sys
import numpy as np
previous,corridor,output=map(Path,sys.argv[1:])
runtime=Path('/home/zhuyupei/alicia_wa_full/.worktrees/protocol-v3-upgrade/.runtime')
sys.path.insert(0,str(runtime));sys.path.insert(0,'/tmp/gen36_calibration_wide_UtseSJdG')
import bounded_board_centering as original
from joint_contract import SingleAxisContract
base=original.motor.load_module('readonly_lookahead_diagnostic',runtime/'bounded_joint_response_diagnostic.py')
t=json.loads((previous/'terminal.json').read_text())
assert t['status']=='completed' and t['commands_published']==1 and t['archive_writer']['archive_complete']
p=json.loads((previous/'proposal.json').read_text())
r=json.loads(next(previous.glob('*_post_hold_geometry.json')).read_text())
settled=next(json.loads(l) for l in (previous/'events.jsonl').read_text().splitlines() if json.loads(l)['event']=='settled')
epoch=settled['stationary']['epoch_ns']
q=np.array(r['accepted_positions_rad']);ref=np.r_[np.deg2rad(p['target_deg']),q[6]]
fk=base.SerialUrdfFk((previous/'robot_description.urdf').read_text(),base.NAMES[:6])
assert fk.model_sha256==p['robot_description_sha256']
model=base.CAMERA.RuntimeColorModel(base.CAMERA.runtime_color_model_evidence(r['camera_parameters'],'camera_link',base.RGB))
gr=base.GripperGeometry(.05,.002,np.array([.0434,.0286,.06]),np.array([.1175,.155,.0774]),.003)
geo=dict(q=q,X=np.array(r['T_tool_camera']),Y=np.array(r['T_base_board']),model=model)
def prove(measured,reference,joint,words):
    delta=np.zeros(6,dtype=int);delta[joint]=words
    c=SingleAxisContract(measured,reference,epoch,delta);target=c.targets[0]
    proof,_=original.prove_board_path(fk,gr,c,joint,measured,target,reference,geo,*fk.limits.T,base._box_corners,base._stage_boxes)
    return target,dict(clearance_lower_mm=proof['minimum_plane_clearance_lower_bound_m']*1000,
                       edge_lower_px=proof['minimum_full_board_edge_lower_bound_px'],
                       cells=proof['continuous_cell_proofs'])
rows=[];preferred=None
for joint,words in [(2,22)]+[(j,w) for j in [0,1,3,4,5] for w in [-22,22]]:
    row=dict(joint=joint+1,words=words,eligible=False)
    try:
        target,proof=prove(q,ref,joint,words)
        row.update(proof)
        if joint==2:
            row.update(eligible=True,role='advance_J3');preferred=row
        else:
            anticipated=q.copy();anticipated[joint]=target[joint]
            second,lookahead=prove(anticipated,target,2,22)
            row.update(eligible=True,role='camera_visibility_compensation',lookahead=lookahead)
    except (RuntimeError,ValueError) as exc:row['reason']=str(exc)
    rows.append(row)
    if preferred:break
if preferred is None:
    good=[r for r in rows if r['eligible']]
    if good:
        preferred=max(good,key=lambda r:(r['lookahead']['edge_lower_px'],r['lookahead']['clearance_lower_mm']))
result=dict(start_dir=str(previous),q_deg=np.rad2deg(q[:6]).tolist(),candidate_steps=rows,preferred=preferred,
    scope='Offline nominal lookahead only. Existing live child must independently re-prove and confirm every one-axis step. No lowered limits or future motion from this file.')
with output.open('x') as f:json.dump(result,f,indent=2,allow_nan=False)
print(json.dumps(result),flush=True)
