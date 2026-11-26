"""Pure-disk recomputation. No device connection or execution."""
import json
import numpy as np
from scipy.spatial.transform import Rotation
from centered import go
import analyze as a
import one_axis as r

read=lambda p:json.loads(p.read_bytes())
old=a.parent/'shift_a01_route'
current=a.q0.copy()
source=read(old/'closest_robust_candidate.json')
source2=read(old/'camera_nearest.json')
prefix=np.concatenate([[a.q0],np.radians([row['q_deg'] for row in source['steps'][19:]])])
ref_station=a.archive.parent.parent/'gen36_fault_pose_board_shift_route_20261124_batch01_s13_j3'
last=read(ref_station/'proposal.json')
terminal=read(ref_station/'terminal.json')
assert terminal['commands_published']==1 and terminal['archive_writer']['archive_complete'] and terminal['status']=='completed'
last_ref=np.radians(last['target_deg'])
err=last_ref-current
start_archive=a.archive.parent.parent/'gen36_fault_pose_fixed_board_20261124_shift_start_a01/board_observations.json'
initial_q=np.array(read(start_archive)['last_joint_positions_rad'])
def change(q0,q1):
    C0=a.fk(q0)@a.X;C1=a.fk(q1)@a.X
    return [1000*np.linalg.norm(C0[:3,3]-C1[:3,3]),np.degrees(np.arccos(np.clip((np.trace(C0[:3,:3].T@C1[:3,:3])-1)/2,-1,1)))]
def nominal_bridge(q,ref,new):
    # Cover the entire six-dimensional nominal SDK bridge including all three poses.
    p=np.array([q,ref,new]);l=p.min(axis=0);h=p.max(axis=0)
    if (l<r.lo).any() or (h>r.hi).any():return None
    return r.bound(((l+h)/2)[None],((h-l)/2)[None])[0]
def join(q,target):
    for w in (.02,.3,.8):
        p,rows,fail=go(q,target,1,w)
        if fail is None:return p,rows
    return None,None
def eval_suffix(key,data):
    # Reconnect at a feasible previously frozen row, then preserve original
    # stepped angular offsets. Numerics on all 8 fresh board transforms.
    q=a.q0.copy();sh=read(old/'closest_robust_candidate.json')['steps']
    anchor_idx=18
    q,bridge=join(q,np.radians(sh[anchor_idx]['q_deg']))
    assert q is not None
    records=list(bridge)
    offset=q-np.radians(sh[anchor_idx]['q_deg'])
    first_bad=None
    for idx,d in enumerate(data['steps'][anchor_idx+1:],anchor_idx+1):
        j=d['joint']-1
        b=r.step_bounds(q,j,np.sign(d['delta']))
        new=np.radians(d['q_deg'])+offset
        delta=np.zeros(6);delta[j]=d['delta']*r.unit
        assert np.max(abs(new-q-delta))<1e-10
        if b is None or (b<[20.,120.,20.]).any():
            first_bad=dict(old_row=idx,joint=j+1,q_deg=np.degrees(q).tolist(),bound=None if b is None else b.tolist());break
        records.append(dict(joint=j+1,delta=d['delta'],q_deg=np.degrees(new).tolist(),lower_px_mm_mm=b.tolist(),old_row=idx))
        q=new
    # Counterfactual coverage along joins and, separately, the nominal bridge assuming
    # constant SDK bias equal to the last confirmed archive until new feedback arrives.
    lastq=a.q0.copy();next_start=a.q0.copy();stages=[];forming=[]
    first_bad_sdk=None
    for k,d in enumerate(records):
        if 'old_row' not in d:d['old_row']=None
        new=np.radians(d['q_deg']);forming.append(d)
        sdb=nominal_bridge(lastq,lastq+err,new+err)
        if sdb is None or (sdb<[20.,120.,20.]).any():
            first_bad_sdk=dict(row=k,sdk_bounds=None if sdb is None else sdb.tolist());break
        d['sdk_bridge_lower_px_mm_mm']=sdb.tolist()
        d['min_combined_px_mm_mm']=np.minimum(d['lower_px_mm_mm'],sdb).tolist()
        d['delta_from_mid_mm_deg']=change(current,new)
        d['delta_from_initial_mm_deg']=change(initial_q,new)
        if k==len(records)-1 or (np.max(abs(np.degrees(np.radians(records[k+1]['q_deg'])-next_start)))>=11.8):
            stages.append(dict(route_row=k,old_row=d['old_row'],q_deg=d['q_deg'],step_count=len(forming),span_deg_max=np.max(abs(np.degrees(new-next_start))),min_continuous_px_mm_mm=np.min([x['min_combined_px_mm_mm'] for x in forming],axis=0).tolist(),delta_from_intermediate_mm_deg=d['delta_from_mid_mm_deg'],delta_from_initial_mm_deg=d['delta_from_initial_mm_deg']))
            forming=[];next_start=new
        lastq=new
    rep=dict(start_station=str(a.archive),start_observations_sha256=a.sha(a.archive.read_bytes()),source_old=str(old/key),source_old_sha256=a.sha((old/key).read_bytes()),initial_from_mid_mm_deg=change(initial_q,current),nominal_sdk_bias_deg=np.degrees(err).tolist(),fresh_q_deg=np.degrees(a.q0).tolist(),segments=stages,stopped_response=first_bad,stopped_sdk=first_bad_sdk,steps=records)
    a.save(key,rep)
    for i,d in enumerate(stages,1):
        m=dict(q_deg=d['q_deg'],board_station=str(a.archive.parent),board_station_sha256=a.sha(a.archive.read_bytes()),geometry_route=str(a.here/key),geometry_route_sha256=a.sha((a.here/key).read_bytes()),route_row_zero_based=d['route_row'],scope='nominal offline geometry; use live proof and measured feedback for every individual command')
        a.save(key.split('.')[0]+'_stage%02d.json'%i,m)
    print(key,first_bad,first_bad_sdk,[(s['route_row'],s['old_row'],tuple(round(n,2) for n in s['delta_from_intermediate_mm_deg']),round(s['min_continuous_px_mm_mm'][0],2)) for s in stages])
if __name__=='__main__':
    eval_suffix('closest_robust_candidate.json',source)
    eval_suffix('camera_nearest.json',source2)
