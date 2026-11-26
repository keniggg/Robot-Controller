"""Offline bounded return ranking toward one recorded SDK reference; live guards remain authoritative."""
import sys,json,hashlib,math
from pathlib import Path
import numpy as np
import rosbag
W=Path.cwd();R=W.parents[1];P=Path(__file__).resolve().parent
M=Path('/home/zhuyupei/ssd_data/实验记录/Robot-Controller/maintenance');C=R/'.runtime/handeye_sampling3_candidate_20261124_a01'
sys.path[:0]=[str(C),str(W/'.runtime')]
from joint_contract import SingleAxisContract
import bounded_board_centering as board
base=board.motor.load_module('return_rank_original',W/'.runtime/bounded_joint_response_diagnostic.py')
def offline(event,args):
 if event in ('socket.connect','socket.bind','socket.sendto'):raise RuntimeError('offline ranking only')
sys.addaudithook(offline)
read=lambda p:json.loads(Path(p).read_text())
plan=read(P/'FROZEN_PLAN.json');previous=Path(sys.argv[1]) if sys.argv[1]!='NONE' else None;out=Path(sys.argv[2])
goal=np.array(plan['goal_reference_words'],dtype=int);start=np.array(plan['start_reference_words'],dtype=int)
if previous is None:
 station=Path(plan['passive_start']);sm=read(station/'station_summary.json');assert sm['accepted']>=8 and not sm['config_changed']
 rows=read(station/'station_frames.json');r=rows[len(rows)//2];q=np.r_[r['q_rad'],plan['gripper_position_rad_domain']];X=np.array(plan['active_X']);Y=np.array(r['T_base_board']);camera=read(station/'camera.json');fingerprint=r['quality']['camera_model_fingerprint'];ref=np.array(plan['start_reference_rad']);epoch=plan['epoch_ns'];xml=(station/'robot_description.urdf').read_text()
else:
 t=read(previous/'terminal.json');assert t['status']=='completed' and t['commands_published']==1 and t['archive_writer']['archive_complete']
 g=read(next(previous.glob('*post_hold_geometry.json')));q=np.array(g['accepted_positions_rad']);X=np.array(g['T_tool_camera']);Y=np.array(g['T_base_board']);camera=g['camera_parameters'];fingerprint=g['quality']['camera_model_fingerprint'];xml=(previous/'robot_description.urdf').read_text()
 with rosbag.Bag(str(previous/'evidence.bag')) as bag:rr=[msg for _,msg,_ in bag.read_messages(topics=['/alicia_d/control_reference']) if msg.header.frame_id=='sdk_manual']
 ref=base.positions(rr[-1]);epoch=next(e['stationary']['epoch_ns'] for e in map(json.loads,(previous/'events.jsonl').read_text().splitlines()) if e['event']=='settled');assert epoch==plan['epoch_ns']
fk=base.SerialUrdfFk(xml,base.NAMES[:6]);assert fk.model_sha256==plan['model_sha256']
model=base.CAMERA.RuntimeColorModel(base.CAMERA.runtime_color_model_evidence(camera,'camera_link',base.RGB));assert model.fingerprint==fingerprint
rw=np.array(board.words(ref),dtype=int);assert rw.shape==(6,)
delta=goal-rw;assert all(int(x)%22==0 for x in delta),'original word lattice changed'
assert all((goal-start)[j]*delta[j]>=0 for j in range(6)),'passed goal reference'
limits=read(M/'gen5_fixed_board_followthrough_chBsdaby/limits.json');lo=np.maximum(fk.limits[:,0],limits['joint_min_rad']);hi=np.minimum(fk.limits[:,1],limits['joint_max_rad'])
grip=base.GripperGeometry(.05,.002,np.array([.0434,.0286,.06]),np.array([.1175,.155,.0774]),.003)
options=[];direction=goal-start
for j in range(6):
 if not delta[j]:continue
 steps=np.zeros(6,dtype=int);steps[j]=22*int(np.sign(delta[j]));r=dict(joint=j+1,words=int(steps[j]),eligible=False)
 try:
  contract=SingleAxisContract(q,ref,epoch,steps);proof,_=board.prove_board_path(fk,grip,contract,j,q,contract.targets[0],ref,dict(q=q,X=X,Y=Y,model=model),lo,hi,base._box_corners,base._stage_boxes,minimum_plane_clearance_m=.02)
  v=rw+steps-start;progress=(v@direction)/(direction@direction);cost=float(np.sum((v-progress*direction)**2))
  r.update(eligible=True,cost=cost,edge_px=proof['minimum_full_board_edge_lower_bound_px'],floor_mm=proof['minimum_plane_clearance_lower_bound_m']*1000)
 except (ValueError,RuntimeError) as exc:r['reason']=str(exc)
 options.append(r)
chosen=min((r for r in options if r['eligible']),key=lambda r:r['cost'],default=None)
report=dict(actual_q_deg=np.degrees(q[:6]).tolist(),reference_words=rw.tolist(),goal_reference_words=goal.tolist(),remaining_steps=int(np.sum(np.abs(delta))//22),target_reached=bool(not np.any(delta)),choices=options,chosen=chosen)
with out.open('x') as f:json.dump(report,f,indent=2)
print(json.dumps(report))
