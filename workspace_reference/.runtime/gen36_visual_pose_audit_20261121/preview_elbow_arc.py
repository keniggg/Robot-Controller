"""Read-only ranking of bounded one-hot proposals toward the next nominal station."""
import argparse
import json
import math
from pathlib import Path
import sys
import numpy as np

parser=argparse.ArgumentParser(description=__doc__)
parser.add_argument('previous',type=Path)
parser.add_argument('corridor',type=Path)
parser.add_argument('output',type=Path)
args=parser.parse_args()
runtime=Path.cwd()/'.runtime';sys.path.insert(0,str(runtime));sys.path.insert(0,'/tmp/gen36_calibration_wide_UtseSJdG')
import bounded_board_centering as original
from joint_contract import SingleAxisContract
base=original.motor.load_module('readonly_wide_board_rank',runtime/'bounded_joint_response_diagnostic.py')

end=json.loads((args.previous/'terminal.json').read_text())
assert end['status']=='completed' and end['commands_published']==1
proposal=json.loads((args.previous/'proposal.json').read_text())
record=json.loads(next(args.previous.glob('*_post_hold_geometry.json')).read_text())
event=next(r for r in (json.loads(l) for l in (args.previous/'events.jsonl').read_text().splitlines()) if r['event']=='settled')
epoch=event['stationary']['epoch_ns']
q=np.array(record['accepted_positions_rad'])
ref=np.r_[np.deg2rad(proposal['target_deg']),q[-1]]
model=base.CAMERA.RuntimeColorModel(base.CAMERA.runtime_color_model_evidence(record['camera_parameters'],'camera_link',base.RGB))
fk=base.SerialUrdfFk((args.previous/'robot_description.urdf').read_text(),base.NAMES[:6])
assert fk.model_sha256==proposal['robot_description_sha256']
g=base.GripperGeometry(.05,.002,np.array([.0434,.0286,.06]),np.array([.1175,.155,.0774]),.003)
geom=dict(q=q,X=np.array(record['T_tool_camera']),Y=np.array(record['T_base_board']),model=model)


rows=[]
q0=q.copy();ref0=ref.copy()
for order,(idx,sgn) in enumerate([(i,-1) for i in range(4)]+[(i,1) for i in range(4,0,-1)]):
    q=q0.copy();ref=ref0.copy();q[2]-=np.radians(idx*22*360/4096);ref[2]-=np.radians(idx*22*360/4096)
    increments=np.zeros(6,dtype=int);increments[2]=sgn*22
    contract=SingleAxisContract(q,ref,epoch,increments)
    try:
        proof,_=original.prove_board_path(fk,g,contract,2,q,contract.targets[0],ref,geom,*fk.limits.T,base._box_corners,base._stage_boxes)
        result=dict(ok=True,edge_px=proof['minimum_full_board_edge_lower_bound_px'],clearance_mm=1000*proof['minimum_plane_clearance_lower_bound_m'])
    except (RuntimeError,ValueError) as exc:result=dict(ok=False,reason=str(exc))
    rows.append(dict(index=idx,sign=sgn,**result));print(rows[-1],flush=True)
with args.output.open('x') as f:json.dump(rows,f,indent=2)
