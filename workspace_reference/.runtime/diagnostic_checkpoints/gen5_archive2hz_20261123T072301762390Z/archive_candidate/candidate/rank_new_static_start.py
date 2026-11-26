"""Offline one-step geometric choice along the reviewed wide-view stations."""
import hashlib,json,math,sys
from pathlib import Path
import numpy as np
import rosbag

previous,plan,output=map(Path,sys.argv[1:4])
stage=sys.argv[4]
candidate=Path(__file__).resolve().parent
runtime=Path.cwd()/'.runtime'
sys.path.insert(0,str(runtime))
sys.path.insert(0,str(candidate))
from joint_contract import SingleAxisContract
import bounded_board_centering as board
base=board.motor.load_module('rank_wide_original',runtime/'bounded_joint_response_diagnostic.py')
def no_network(event,args):
    if event in ('socket.connect','socket.bind','socket.sendto'):
        raise RuntimeError('Offline geometric ranking cannot access network')
sys.addaudithook(no_network)
read=lambda p:json.loads(p.read_bytes())
term=read(previous/'terminal.json')
assert term['status']=='failed' and term['commands_published']==0 and term['archive_writer']['archive_complete']
assert term['reason'].startswith('continuous explicit joint box violates 20 mm plane / 20 px board margin')
g=read(previous/'baseline_geometry.json')
event=next(e for e in (json.loads(v) for v in (previous/'events.jsonl').read_text().splitlines()) if e['event']=='extended_stationary_hold' and e['label']=='new_batch_baseline')
epoch=event['stationary']['epoch_ns']
with rosbag.Bag(str(previous/'evidence.bag')) as bag:
    refs=[msg for _,msg,_ in bag.read_messages(topics=['/alicia_d/control_reference']) if msg.header.frame_id=='sdk_manual']
assert refs
reference=base.positions(refs[-1])
last_success=previous.parent/'gen5_plane20_wide_continuation_20261123T051849612595Z_stage20_s03_j6'
assert board.words(reference)==board.words(np.r_[np.radians(read(last_success/'proposal.json')['target_deg']),reference[6]]), 'SDK hold differs from prior target; do not infer unchanged ownership'
q=np.asarray(g['accepted_positions_rad'])
fk=base.SerialUrdfFk((previous/'robot_description.urdf').read_text(),base.NAMES[:6])
assert fk.model_sha256=='7812d6b69e854ed9f37b4e3cbd813ecd53dab3504065b2d04d287abc6fd852e0'
model=base.CAMERA.RuntimeColorModel(base.CAMERA.runtime_color_model_evidence(g['camera_parameters'],'camera_link',base.RGB))
assert g['quality']['camera_model_fingerprint']==model.fingerprint
X,Y=np.asarray(g['T_tool_camera']),np.asarray(g['T_base_board'])
geometry=dict(q=q,X=X,Y=Y,model=model)
grip=base.GripperGeometry(.05,.002,np.array([.0434,.0286,.06]),np.array([.1175,.155,.0774]),.003)
m=previous.parent
limits=read(m/'gen5_fixed_board_followthrough_chBsdaby/limits.json')
lo=np.maximum(fk.limits[:,0],limits['joint_min_rad'])
hi=np.minimum(fk.limits[:,1],limits['joint_max_rad'])
goal=np.radians(read(plan)['camera_rotation_targets_deg'][stage]['q_deg'])
origin_path=m/'gen5_current_board_return_elbow_20261123T034611756192Z_s03_j2'
origin=read(next(origin_path.glob('*_post_hold_geometry.json')))
start=np.asarray(origin['accepted_positions_rad'])[:6]
delta=goal-start
qdeg=np.degrees(q[:6])
error=np.degrees(goal-q[:6])
complete=bool(np.max(np.abs(error))<=1.4)
options=[]
if not complete:
    for j in range(6):
        if abs(error[j])<=1.4: continue
        direction=1 if delta[j]>0 else -1
        # Never reverse a joint to chase quantization around a waypoint.
        if direction*error[j]<=0: continue
        increments=np.zeros(6,dtype=int);increments[j]=direction*22
        try:
            contract=SingleAxisContract(q,reference,epoch,increments)
            target=contract.targets[0]
            # Approximate response only ranks candidates; it does not prove motion.
            predicted=q[:6].copy();predicted[j]+=direction*22*2*math.pi/4096
            progress=np.clip(np.dot(predicted-start,delta)/np.dot(delta,delta),0,1)
            residual=np.degrees(predicted-start-progress*delta)
            cost=float(np.dot(residual,residual)-4.*progress)
            options.append((cost,j,contract,target))
        except (ValueError,RuntimeError) as exc:
            options.append((float('inf'),j,str(exc),None))
rows=[];chosen=None
for cost,j,contract,target in sorted(options,key=lambda v:v[0]):
    row={'joint':j+1,'words':22 if delta[j]>0 else -22}
    try:
        if target is None:raise RuntimeError(contract)
        row['route_order_cost']=cost
        proof,_=board.prove_board_path(fk,grip,contract,j,q,target,reference,geometry,lo,hi,base._box_corners,base._stage_boxes,minimum_plane_clearance_m=.02)
        row.update(eligible=True,target_deg=np.degrees(target[:6]).tolist(),edge_lower_px=proof['minimum_full_board_edge_lower_bound_px'],plane_lower_mm=1000*proof['minimum_plane_clearance_lower_bound_m'],depth_lower_mm=1000*proof['minimum_board_depth_lower_bound_m'])
        chosen=row;rows.append(row);break
    except (ValueError,RuntimeError) as exc:
        row.update(eligible=False,reason=str(exc));rows.append(row)
C0=fk(start)@X;C=fk(q[:6])@X
angle=math.degrees(math.acos(np.clip((np.trace(C0[:3,:3].T@C[:3,:3])-1)/2,-1,1)))
result={'previous':str(previous),'stage':stage,'q_deg':qdeg.tolist(),'goal_q_deg':np.degrees(goal).tolist(),'remaining_deg':error.tolist(),'nominal_camera_angle_from_route_start_deg':angle,'stage_reached':complete,'chosen':chosen,'candidates':rows,'epoch_ns':epoch,'source_stamp_ns':g['source_stamp_ns'],'plan_sha256':hashlib.sha256(plan.read_bytes()).hexdigest(),'scope':'Offline geometry only; original live proof remains mandatory'}
with output.open('x') as f:json.dump(result,f,indent=2,allow_nan=False)
print(json.dumps(result),flush=True)
if not complete and chosen is None:raise SystemExit(2)
