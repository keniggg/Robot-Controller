"""Only offline function calls, with saved inputs. No ROS initialization."""
import json,os,sys,time
import numpy as np
import analyze as a
from rebase import ref_station,err
sys.path[:0]=[str(a.parent/'fault_pose_rebound_step'),str(a.wt/'.runtime')]
import bounded_board_centering as board
from joint_contract import SingleAxisContract
base=board.motor.load_module('original_offline',a.wt/'.runtime/bounded_joint_response_diagnostic.py')
stored=json.loads((ref_station/'center_J3_post_hold_geometry.json').read_bytes())
configuration=stored['camera_parameters'].copy()
configuration['runtime_profile']=a.board['camera_runtime_profile']
cam=base.CAMERA.RuntimeColorModel(base.CAMERA.runtime_color_model_evidence(configuration,'camera_link',base.RGB))
assert all(row['quality']['camera_model_fingerprint']==cam.fingerprint for row in a.board['rows'])
grip=a.grip
steps=json.loads((a.here/'fine_batch_summary.json').read_bytes())['steps'][0]['nominal_steps']
selected=[0,int(np.argmin([row['lower_px_mm_mm'][0] for row in steps]))]
if selected[0]==selected[1]:selected=[0]
op=stored['accepted_positions_rad'][6]
results=[]
for i in selected:
    q=a.q0 if i==0 else np.radians(steps[i-1]['nominal_q_deg'])
    qfull=np.r_[q,op];ref=np.r_[q+err,op]
    increments=np.zeros(6,dtype=int);j=steps[i]['axis']-1;increments[j]=steps[i]['nominal_delta_words']
    c=SingleAxisContract(qfull,ref,a.board['epoch_ns'],increments)
    # This additional check uses the archived routine itself on the middle board
    # row. The independent all-eight-row proof and both opening extremes remain separate.
    t=time.monotonic()
    picked=len(a.br)//2;Y=a.br[picked]
    try:
        proof,_=board.prove_board_path(a.fk,grip,c,j,qfull,c.targets[0],ref,dict(q=qfull,X=a.mount,Y=Y,model=cam),*a.fk.limits.T,base._box_corners,base._stage_boxes,minimum_plane_clearance_m=.02)
        r=dict(step=i,axis=int(j+1),words=int(increments[j]),board_row=picked,origin_pose_observed=i==0,computed=dict(edge_px=proof['minimum_full_board_edge_lower_bound_px'],depth_mm=proof['minimum_board_depth_lower_bound_m']*1000,cad_plane_mm=proof['minimum_plane_clearance_lower_bound_m']*1000,cells=proof['continuous_cell_proofs']),duration=time.monotonic()-t)
    except (RuntimeError,ValueError) as exc:r=dict(step=i,board_row=picked,exception=str(exc),duration=time.monotonic()-t)
    results.append(r);a.save('original_guard_selective_replay.json',results);print(r,flush=True)
