"""Offline next-target ranking from a separately acquired static station after a closed interruption."""
import hashlib,json,math,sys
from pathlib import Path
import numpy as np
import rosbag
station,monitor,previous,plan,output=map(Path,sys.argv[1:6]);stage=sys.argv[6]
candidate=Path(__file__).resolve().parent;runtime=Path.cwd()/'.runtime'
sys.path.insert(0,str(runtime));sys.path.insert(0,str(candidate))
from joint_contract import SingleAxisContract
import bounded_board_centering as board
base=board.motor.load_module('rank_wide_original',runtime/'bounded_joint_response_diagnostic.py')
def no_network(event,args):
    if event in ('socket.connect','socket.bind','socket.sendto'):raise RuntimeError('Offline ranking only')
sys.addaudithook(no_network)
read=lambda p:json.loads(p.read_bytes())
term=read(previous/'terminal.json')
assert term['status']=='failed' and term['commands_published']==1 and term['archive_writer']['archive_complete']
assert term['reason']=='fresh measured and wire reference evidence unavailable'
for line in (station/'SHA256SUMS').read_text().splitlines():
    digest,name=line.split('  ',1);assert hashlib.sha256((station/name).read_bytes()).hexdigest()==digest
for name,digest in read(monitor/'sha256.json').items():
    assert hashlib.sha256((monitor/name).read_bytes()).hexdigest()==digest
sm=read(station/'station_summary.json');tm=read(monitor/'summary.json')
assert sm['accepted']>=8 and not sm['config_changed']
assert not tm['overflow'] and not tm['errors'] and tm['failure'] is None and tm['motion_commands']==0
rows=[json.loads(line) for line in (monitor/'messages.jsonl').read_text().splitlines()]
a=[r for r in rows if r['topic']=='/alicia_d/accepted_joint_states'];refs=[r for r in rows if r['topic']=='/alicia_d/control_reference']
assert len(a)>=590 and len(refs)>=490
assert max(x['receipt_gap_ms'] for x in tm['topics']['/alicia_d/accepted_joint_states']['largest_gaps'])<=250
assert all(r['value'].startswith('CONFIRMED:') for r in rows if r['topic']=='/alicia_d/actuation_status')
assert np.max(np.ptp([r['position'][:6] for r in a],axis=0))<=math.radians(.15)
reference=np.asarray(refs[-1]['position']);q=np.asarray(a[-1]['position'])
assert all(r['frame_id']=='sdk_manual' and board.words(np.asarray(r['position']))==board.words(reference) for r in refs)
assert board.words(reference)==board.words(np.r_[np.radians(read(previous/'proposal.json')['target_deg']),reference[6]])
event=next(e for e in (json.loads(v) for v in (previous/'events.jsonl').read_text().splitlines()) if e['event']=='settled')
epoch=event['stationary']['epoch_ns']
frames=read(station/'station_frames.json');row=frames[len(frames)//2]
assert max(abs(q[:6]-np.asarray(row['q_rad'])))<=math.radians(.15)
fk=base.SerialUrdfFk((station/'robot_description.urdf').read_text(),base.NAMES[:6])
assert fk.model_sha256=='7812d6b69e854ed9f37b4e3cbd813ecd53dab3504065b2d04d287abc6fd852e0'
model=base.CAMERA.RuntimeColorModel(base.CAMERA.runtime_color_model_evidence(read(station/'camera.json'),'camera_link',base.RGB))
assert row['quality']['camera_model_fingerprint']==model.fingerprint
X=np.linalg.solve(fk(row['q_rad']),np.asarray(row['T_base_camera']))
assert np.allclose(X,read(previous/'baseline_geometry.json')['T_tool_camera'],atol=1e-9,rtol=0)
Y=np.asarray(row['T_base_board'])
g={'source_stamp_ns':row['stamp_ns']}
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
        chosen=chosen or row;rows.append(row)
    except (ValueError,RuntimeError) as exc:
        row.update(eligible=False,reason=str(exc));rows.append(row)
C0=fk(start)@X;C=fk(q[:6])@X
angle=math.degrees(math.acos(np.clip((np.trace(C0[:3,:3].T@C[:3,:3])-1)/2,-1,1)))
result={'previous':str(previous),'stage':stage,'q_deg':qdeg.tolist(),'goal_q_deg':np.degrees(goal).tolist(),'remaining_deg':error.tolist(),'nominal_camera_angle_from_route_start_deg':angle,'stage_reached':complete,'chosen':chosen,'candidates':rows,'epoch_ns':epoch,'source_stamp_ns':g['source_stamp_ns'],'plan_sha256':hashlib.sha256(plan.read_bytes()).hexdigest(),'passive_station':str(station),'passive_timing':str(monitor),'interrupted_step_remains_failed':True,'scope':'Separate fresh-batch geometric proposal only; no failed step reclassified, no physical retry, live guards remain mandatory'}
with output.open('x') as f:json.dump(result,f,indent=2,allow_nan=False)
print(json.dumps(result),flush=True)
if not complete and chosen is None:raise SystemExit(2)
