"""Rank target-directed axis steps with the original full-box check offline."""
import json
from pathlib import Path
import sys

import numpy as np
import rosbag


station=Path(sys.argv[1]).resolve()
home=Path(__file__).resolve().parent
sys.path[:0]=[str(home/'fault_pose_rebound_step'),str(Path.cwd()/'.runtime')]
import bounded_board_centering as board
from joint_contract import SingleAxisContract


def network(event, args):
    if event in ('socket.connect','socket.bind','socket.sendto'):
        raise AssertionError('offline geometry only')


sys.addaudithook(network)
base=board.motor.load_module('full_box_offline',Path.cwd()/'.runtime/bounded_joint_response_diagnostic.py')
load=lambda p:json.loads(p.read_text())
g=load(next(station.glob('*_post_hold_geometry.json')))
terminal=load(station/'terminal.json')
assert terminal['status']=='completed' and terminal['archive_writer']['archive_complete']
settled=next(row for line in (station/'events.jsonl').read_text().splitlines()
             for row in (json.loads(line),) if row['event']=='settled')
epoch=settled['stationary']['epoch_ns']
with rosbag.Bag(str(station/'evidence.bag')) as bag:
    reference=next(msg for _,msg,_ in reversed(list(bag.read_messages(topics=['/alicia_d/control_reference'])))
                   if msg.header.frame_id=='sdk_manual')
q=np.array(g['accepted_positions_rad'])
r=base.positions(reference)
assert board.words(r)==board.words(np.r_[np.radians(load(station/'proposal.json')['target_deg']), r[6]])
f=base.SerialUrdfFk((station/'robot_description.urdf').read_text(),base.NAMES[:6])
assert f.model_sha256=='636caf20c904a121d97e87914997f7329629b887a3b3a0ac649a369498e3c342'
cam=base.CAMERA.RuntimeColorModel(base.CAMERA.runtime_color_model_evidence(g['camera_parameters'],'camera_link',base.RGB))
assert g['quality']['camera_model_fingerprint']==cam.fingerprint
grip=base.GripperGeometry(.05,.002,np.array([.0434,.0286,.06]),np.array([.1175,.155,.0774]),.003)
geo=dict(q=q,X=np.array(g['T_tool_camera']),Y=np.array(g['T_base_board']),model=cam)
target=np.array(load(Path(sys.argv[2]))['q_deg'] if len(sys.argv)>2
                else load(home/'new_board_view_options.json')['initial']['q_deg'])
rows=[]
for i,d in enumerate(target-np.degrees(q[:6])):
    if abs(d)<=1.4:
        continue
    increments=np.zeros(6,dtype=int)
    increments[i]=22 if d>0 else -22
    try:
        contract=SingleAxisContract(q,r,epoch,increments)
        check,_=board.prove_board_path(f,grip,contract,i,q,contract.targets[0],r,geo,
            *f.limits.T,base._box_corners,base._stage_boxes,minimum_plane_clearance_m=.020)
    except (RuntimeError,ValueError) as e:
        rows.append(dict(joint=i+1,words=int(increments[i]),accepted=False,message=str(e)))
        continue
    rows.append(dict(joint=i+1,words=int(increments[i]),accepted=True,
                     edge_px=check['minimum_full_board_edge_lower_bound_px'],
                     clearance_mm=1000*check['minimum_plane_clearance_lower_bound_m'],
                     commanded_q_deg=np.degrees(contract.targets[0][:6]).tolist()))
print(json.dumps(rows,indent=2))
