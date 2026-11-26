"""Offline ordering and proof of a fixed-board one-hot prefix from a sealed station."""
import argparse
import hashlib
import json
import os
import sys
import time
from pathlib import Path

import numpy as np

def digest(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()

def read(path):
    return json.loads(path.read_bytes())

p=argparse.ArgumentParser(description=__doc__)
p.add_argument('station',type=Path)
p.add_argument('corridor',type=Path)
p.add_argument('output',type=Path)
p.add_argument('--length',type=int,default=10)
p.add_argument('--fraction',type=float,default=.1)
args=p.parse_args()
assert os.environ.get('ROS_MASTER_URI')=='http://127.0.0.1:1'
assert 4<=args.length<=12
wt=Path('/home/zhuyupei/alicia_wa_full/.worktrees/protocol-v3-upgrade')
runtime=wt/'.runtime'
probe=Path('/tmp/gen36_calibration_wide_UtseSJdG')
sys.path[:0]=[str(runtime),str(probe)]
import bounded_board_centering as original
from joint_contract import SingleAxisContract
base=original.motor.load_module('offline_board_diagnostic',runtime/'bounded_joint_response_diagnostic.py')
src=args.station
geo_path=next(src.glob('*_post_hold_geometry.json'))
terminal=read(src/'terminal.json')
assert terminal['status']=='completed' and terminal['commands_published']==1 and terminal['archive_writer']['archive_complete']
epoch=next(json.loads(line)['stationary']['epoch_ns'] for line in (src/'events.jsonl').read_text().splitlines() if json.loads(line)['event']=='settled')
proposal=read(src/'proposal.json')
g=read(geo_path)
q=np.array(g['accepted_positions_rad'])
ref=np.r_[np.deg2rad(proposal['target_deg']),q[6]]
fk=base.SerialUrdfFk((src/'robot_description.urdf').read_text(),base.NAMES[:6])
assert fk.model_sha256==proposal['robot_description_sha256']
model=base.CAMERA.RuntimeColorModel(base.CAMERA.runtime_color_model_evidence(g['camera_parameters'],'camera_link',base.RGB))
grip=base.GripperGeometry(.05,.002,np.array([.0434,.0286,.06]),np.array([.1175,.155,.0774]),.003)
geometry=dict(q=q.copy(),X=np.array(g['T_tool_camera']),Y=np.array(g['T_base_board']),model=model)
corridor=read(args.corridor)
assert digest(Path(corridor['s27_source']))==corridor['s27_hash']
anchor=next(np.array(row['q_deg']) for row in corridor['rows'] if abs(row['fraction']-args.fraction)<1e-8)
failure=np.array(corridor['actual_failure_deg'])
corners=np.array([[x,y,0.,1.] for x in (0.,.18) for y in (0.,.135)])
world=(corners@geometry['Y'].T)[:,:3]
ci=model.evidence['color_intrinsics']
def edge(state):
    camera=fk(state[:6])@geometry['X']
    points=(world-camera[:3,3])@camera[:3,:3]
    pix=np.array([model.sdk.rs2_project_point_to_pixel(model.intrinsics,[-y,-z,x]) for x,y,z in points])
    return float(np.min([pix[:,0].min(),ci['width']-1-pix[:,0].max(),pix[:,1].min(),ci['height']-1-pix[:,1].max()]))

def rank_options(q,ref):
    out=[]
    for j in (1,2,4,3,5,0):
        diff=anchor[j]-np.degrees(ref[j])
        if abs(diff)<.96:
            continue
        sign=1 if diff>0 else -1
        inc=np.zeros(6,dtype=int);inc[j]=22*sign
        c=SingleAxisContract(q,ref,epoch,inc)
        target=c.targets[0]
        projected=q.copy();projected[j]=target[j]
        end=edge(projected)
        over=q.copy();over[j]+=sign*np.radians(4.8)
        reverse=q.copy();reverse[j]-=sign*np.radians(.5)
        worst=min(edge(q),edge(over),edge(reverse))
        # Favor moves that presently offer original-proof margin; reward forward J2/J3.
        score=(min(worst,65.)*.65+min(end,100.)*.25+min(abs(diff),10.)*.5+(8 if j in (1,2) else 0))
        out.append((score,j,int(22*sign),c,target,end,worst))
    return sorted(out,key=lambda x:-x[0])

def verify(q,ref,j,contract):
    proof,_=original.prove_board_path(fk,grip,contract,j,q,contract.targets[0],ref,geometry,*fk.limits.T,base._box_corners,base._stage_boxes)
    return dict(edge_px=proof['minimum_full_board_edge_lower_bound_px'],depth_mm=1000*proof['minimum_board_depth_lower_bound_m'],clearance_mm=1000*proof['minimum_plane_clearance_lower_bound_m'],cells=proof['continuous_cell_proofs'],whole_rectangle_scene_proof=proof['whole_rectangle_scene_proof'],moveit_count=proof['moveit_samples'])
inputs=[geo_path,src/'terminal.json',src/'proposal.json',src/'events.jsonl',src/'robot_description.urdf',args.corridor,probe/'wider_board_step.py',probe/'joint_contract.py',runtime/'bounded_board_centering.py',runtime/'bounded_joint_response_diagnostic.py',runtime/'bootstrap_mixed_geometry.py',runtime/'bounded_motor_centering.py',Path(__file__)]
report=dict(inputs={str(path.resolve()):digest(path) for path in inputs},start_q_deg=np.degrees(q[:6]).tolist(),start_reference_deg=np.degrees(ref[:6]).tolist(),target_anchor_deg=anchor.tolist(),actual_failure_deg=failure.tolist(),steps=[],rejected=[],description='First step uses the sealed measured joints and SDK reference. Subsequent modeled joints reach only the edited-axis nominal target, others retain their measured values. Each step uses the original offline full-box proof and prior board geometry. Online whole-arm and feedback checks are required by each live original entry; no ROS interfaces are used.')
print('model start edge',edge(q),'goal',anchor,flush=True)
for index in range(args.length):
    for score,j,words,contract,target,center,worst in rank_options(q,ref):
        start=time.monotonic()
        try:
            proof=verify(q,ref,j,contract)
        except (RuntimeError,ValueError) as exc:
            report['rejected'].append(dict(index=index+1,j=j+1,words=words,reason=str(exc)))
            print('rejected',index+1,j+1,words,str(exc),flush=True)
            continue
        projected=q.copy();projected[j]=target[j]
        row=dict(index=index+1,joint=j+1,words=words,expected_measured_deg=np.degrees(projected[:6]).tolist(),target_deg=np.degrees(target[:6]).tolist(),proof=proof)
        report['steps'].append(row)
        print('eligible',index+1,j+1,words,round(proof['edge_px'],2),round(proof['clearance_mm'],2),round(proof['depth_mm'],2),round(time.monotonic()-start,2),flush=True)
        ref=target;q=projected
        break
    else:
        print('no additional eligible target-directed edge',flush=True)
        break
report['end_q_deg']=np.degrees(q[:6]).tolist()
report['input_count']=len(inputs)
with args.output.open('x') as f:json.dump(report,f,indent=2,allow_nan=False)
