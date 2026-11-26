"""Rank the four small J2/J3 edits against current recorded board geometry."""
import copy
import hashlib
import json
import math
import os
from pathlib import Path
import sys

import numpy as np
import rosbag

m,batch,reference,output=map(Path,sys.argv[1:5])
threshold=float(sys.argv[5])
runtime=Path.cwd()/'.runtime'
sys.path.insert(0,str(runtime))
sys.path.insert(0,str(m/'gen36_calibration_batch_20261121_c37_c48'))
sys.path.insert(0,str(Path(__file__).resolve().parent))
from joint_contract import SingleAxisContract
import bounded_board_centering as board
base=board.motor.load_module('rk_current_station',runtime/'bounded_joint_response_diagnostic.py')
def offline(event,args):
    if event in ('socket.connect','socket.bind','socket.sendto'):
        raise RuntimeError('Network access disabled in this comparison')
sys.addaudithook(offline)
read=lambda f:json.loads(f.read_bytes())
previous=next(s for s in reversed(read(batch/'result.json')['steps']) if s['terminal']['commands_published']==1)
path=Path(previous['path'])
g=read(next(path.glob('*_post_hold_geometry.json')))
event=next(e for e in (json.loads(line) for line in (path/'events.jsonl').read_text().splitlines()) if e['event']=='settled')
epoch=event['stationary']['epoch_ns']
with rosbag.Bag(str(path/'evidence.bag')) as bag:
    ref=[msg for _,msg,_ in bag.read_messages(topics=['/alicia_d/control_reference']) if msg.header.frame_id=='sdk_manual']
assert ref
q_ref=base.positions(ref[-1])
assert board.words(q_ref)==board.words(np.r_[np.radians(read(path/'proposal.json')['target_deg']),q_ref[6]])
q=np.array(g['accepted_positions_rad'])
fk=base.SerialUrdfFk((path/'robot_description.urdf').read_text(),base.NAMES[:6])
assert fk.model_sha256=='7812d6b69e854ed9f37b4e3cbd813ecd53dab3504065b2d04d287abc6fd852e0'
camera=g['camera_parameters']
model=base.CAMERA.RuntimeColorModel(base.CAMERA.runtime_color_model_evidence(camera,'camera_link',base.RGB))
assert g['quality']['camera_model_fingerprint']==model.fingerprint
X=np.asarray(g['T_tool_camera'])
Y=np.asarray(g['T_base_board'])
geom=dict(q=q,X=X,Y=Y,model=model)
grip=base.GripperGeometry(.05,.002,np.array([.0434,.0286,.06]),np.array([.1175,.155,.0774]),.003)
limits=read(m/'gen5_fixed_board_followthrough_chBsdaby/limits.json')
lo=np.maximum(fk.limits[:,0],limits['joint_min_rad'])
hi=np.minimum(fk.limits[:,1],limits['joint_max_rad'])
first=np.radians(read(reference/'station_summary.json')['representative_joint_deg'])
origin=fk(first)@X
def angle(q):
    camera=fk(q[:6])@X
    return math.degrees(math.acos(np.clip((np.trace((origin[:3,:3].T@camera[:3,:3]))-1)/2,-1,1)))
rows=[]
for joint,code in ((2,-22),(3,-22),(4,-22),(5,-22),(6,-22),(3,22)):
    d=np.zeros(6,dtype=int)
    d[joint-1]=code
    row={'joint':joint,'words':code}
    try:
        c=SingleAxisContract(q,q_ref,epoch,d)
        target=c.targets[0]
        proof,_=board.prove_board_path(fk,grip,c,joint-1,q,target,q_ref,geom,lo,hi,base._box_corners,base._stage_boxes,
                                        minimum_plane_clearance_m=threshold)
        row.update(eligible=True,planned_q_deg=np.degrees(target[:6]).tolist(),
                   change_in_net_view_angle_deg=angle(target)-angle(q),
                   edge_lower_px=proof['minimum_full_board_edge_lower_bound_px'],
                   clearance_lower_mm=1000*proof['minimum_plane_clearance_lower_bound_m'])
    except (ValueError,RuntimeError) as exc:
        row.update(eligible=False,reason=str(exc))
    rows.append(row)
result=dict(source=str(path),station_stamp_ns=g['source_stamp_ns'],epoch_ns=epoch,
            q_deg=np.degrees(q[:6]).tolist(),angle_before_deg=angle(q),physical_clearance_requirement_m=threshold,
            rank=rows,scope='Geometric offline rank. Actual joint step requires fresh original on-robot proof and evidence.')
with output.open('x') as stream:
    json.dump(result,stream,indent=2,allow_nan=False)
print(json.dumps(result,ensure_ascii=False))
