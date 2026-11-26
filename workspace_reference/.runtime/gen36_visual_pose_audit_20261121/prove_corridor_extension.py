"""Pure offline candidate sequence through a fixed, archived calibration board."""
import json,sys,math
from pathlib import Path
import numpy as np
station,corridor,outdir,prior=map(Path,sys.argv[1:])
wt=Path('/home/zhuyupei/alicia_wa_full/.worktrees/protocol-v3-upgrade/.runtime')
sys.path.insert(0,str(wt));sys.path.insert(0,'/tmp/gen36_calibration_wide_UtseSJdG')
import bounded_board_centering as guard
from joint_contract import SingleAxisContract,QUANTUM
base=guard.motor.load_module('archived_offline_pathcheck',wt/'bounded_joint_response_diagnostic.py')
g=json.loads(next(station.glob('*post_hold_geometry.json')).read_bytes());p=json.loads((station/'proposal.json').read_bytes())
epoch=next(json.loads(l)['stationary']['epoch_ns'] for l in (station/'events.jsonl').read_text().splitlines() if json.loads(l)['event']=='settled')
q=np.asarray(g['accepted_positions_rad']);r=np.r_[np.deg2rad(p['target_deg']),q[6]];orig=q.copy()
fk=base.SerialUrdfFk((station/'robot_description.urdf').read_text(),base.NAMES[:6]);assert fk.model_sha256==p['robot_description_sha256']
geo=dict(q=q,Y=np.array(g['T_base_board']),X=np.array(g['T_tool_camera']),model=base.CAMERA.RuntimeColorModel(base.CAMERA.runtime_color_model_evidence(g['camera_parameters'],'camera_link',base.RGB)))
grip=base.GripperGeometry(.05,.002,np.array([.0434,.0286,.06]),np.array([.1175,.155,.0774]),.003)
anchors=json.loads(corridor.read_bytes())['rows']
priorrows=[json.loads(l) for l in prior.read_text().splitlines()]
latest=next(d for d in reversed(priorrows) if 'anticipated_q_deg' in d)
bias=r-q;q[:6]=np.deg2rad(latest['anticipated_q_deg']);r=q+bias
outdir.mkdir(exist_ok=False)
with (outdir/'proposed_geometry.jsonl').open('x',buffering=1) as log:
 for index,a in enumerate(anchors):
    if a['fraction']<.5:continue
    target=np.deg2rad(a['q_deg'])
    while True:
        debt=(target-q[:6])/(22*QUANTUM); order=[j for j in np.argsort(-np.abs(debt)) if abs(debt[j])>.53]
        if not order:print('reached',index,np.rad2deg(q[:6]).round(1),flush=True);break
        failed=[];pick=None
        for j in order:
            words=int(np.sign(debt[j])*22);vec=np.zeros(6,dtype=int);vec[j]=words
            try:
                c=SingleAxisContract(q,r,epoch,vec);tar=c.targets[0]
                pr,_=guard.prove_board_path(fk,grip,c,j,q,tar,r,geo,*fk.limits.T,base._box_corners,base._stage_boxes)
            except (ValueError,RuntimeError) as exc:
                failed.append(dict(axis=int(j)+1,reason=str(exc)));continue
            pick=dict(anchor=index,axis=int(j)+1,words=words,start_deg=np.rad2deg(q[:6]).tolist(),sdk_reference_deg=np.rad2deg(r[:6]).tolist(),
              lower_plane_mm=1000*pr['minimum_plane_clearance_lower_bound_m'],lower_edge_px=pr['minimum_full_board_edge_lower_bound_px'],lower_depth_mm=1000*pr['minimum_board_depth_lower_bound_m'],cells=pr['continuous_cell_proofs'],earlier_rejections=failed)
            r=tar.copy();q=q.copy();q[j]+=words*QUANTUM
            pick['anticipated_q_deg']=np.rad2deg(q[:6]).tolist();break
        if pick is None:
            print('no eligible axis', index, np.rad2deg(q[:6]),failed,flush=True);log.write(json.dumps(dict(status='stalled',anchor=index,q_deg=np.rad2deg(q[:6]).tolist(),failed=failed))+'\n');sys.exit(0)
        print(index,pick['axis'],pick['words'],round(pick['lower_plane_mm'],1),round(pick['lower_edge_px'],1),flush=True)
        log.write(json.dumps(pick)+'\n')
