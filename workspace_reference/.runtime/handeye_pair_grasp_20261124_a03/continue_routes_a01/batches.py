"""Counterfactual 22-word nominal stops, compatible with the frozen target format."""
import json
import numpy as np
import analyze as a
import one_axis as r
from rebase import change,initial_q,nominal_bridge,err
path=a.here/'closest_robust_candidate.json'
d=json.loads(path.read_bytes());qs=np.radians([s['q_deg'] for s in d['steps']])
word22=22*r.unit;tolerance=np.radians(1.4)
def run(q,goal,bias):
    anchor=q.copy();points=[];lines=[];d=goal-q
    move_dir=d.copy()
    for _ in range(13):
        remains=goal-q;opts=[]
        if np.max(abs(remains))<=tolerance:return q,lines
        for j in np.flatnonzero(abs(remains)>tolerance):
            di=np.sign(remains[j]);v=q.copy();v[j]+=di*word22
            reference=q+bias;sent=reference.copy();sent[j]+=di*word22
            if np.max(abs(sent-q))>np.radians(4.8) or np.sign(sent[j]-q[j])!=di:continue
            b=r.step_bounds(q,j,di);sdk=nominal_bridge(q,reference,sent)
            if b is None or sdk is None:continue
            low=np.minimum(b,sdk)
            if (low<[20.,120.,20.]).any():continue
            distance=v-anchor
            frac=np.clip(distance@move_dir/max(1e-12,move_dir@move_dir),0,1)
            off=np.degrees(distance-frac*move_dir)
            opts.append((off@off-.1*min(low[0]-20.,50.),j,v,low,di))
        if not opts:return None,None
        _,j,q,low,di=min(opts,key=lambda x:x[0])
        lines.append(dict(axis=int(j+1),nominal_delta_words=int(di*22),nominal_q_deg=np.degrees(q).tolist(),lower_px_mm_mm=low.tolist()))
    if np.max(abs(goal-q))<=tolerance:return q,lines
    return None,None
def discrete_count(q,t):
    return np.maximum(0,np.ceil((abs(t-q)-tolerance-1e-12)/word22)).astype(int)
def make():
    q=a.q0.copy();num=0;start_index=0;table=[];records=[]
    while start_index<len(qs):
        candidates=[]
        for i,t in enumerate(qs[start_index:],start_index):
            # Cap estimate at 10, leaving three original single-command slots for variation.
            estimate=discrete_count(q,t)
            if np.max(abs(np.degrees(t-q)))>=9.75 or sum(estimate)>10:break
            end,steps=run(q.copy(),t,err)
            if end is None or not steps: continue
            candidates.append((i,t,estimate,end,steps))
        if not candidates:break
        i,t,est,end,steps=candidates[-1]
        num+=1
        obj=dict(q_deg=d['steps'][i]['q_deg'],board_station=str(a.archive.parent),board_station_sha256=a.sha(a.archive.read_bytes()),geometry_route=str(path),geometry_route_sha256=a.sha(path.read_bytes()),route_row_zero_based=i,first_start_deg=np.degrees(q).tolist(),maximum_axis_delta_deg=float(np.max(abs(np.degrees(q-t)))),ideal_wire_22_count_per_axis=est.tolist(),conditional_nominal_steps=len(steps),conditional_lower_px_mm_mm=np.min([s['lower_px_mm_mm'] for s in steps],axis=0).tolist(),predicted_from_current_mm_deg=change(a.q0,end),predicted_from_initial_mm_deg=change(initial_q,end),expected_feedback_model='measured change exactly 22 counts per active step; SDK predecessor bias from last closed s13 held constant',scope='Counterfactual geometry only; subsequent segment initial_q must be independently re-bound to actual stationary measurement and current SDK owner before use')
        file='fresh_measured_head.json' if num==1 else 'conditional_following_%02d.json'%num
        a.save(file,obj);table.append(dict(file=file,**obj));records.append(dict(segment=num,nominal_steps=steps))
        q=end;start_index=i+1
    a.save('fine_batch_summary.json',dict(source=str(a.archive),segments=table,accepted_route_prefix_through_row=start_index-1,steps=records))
    print([(p['file'],p['route_row_zero_based'],p['ideal_wire_22_count_per_axis'],p['conditional_lower_px_mm_mm'],p['predicted_from_initial_mm_deg']) for p in table[:6]])
if __name__=='__main__':make()
