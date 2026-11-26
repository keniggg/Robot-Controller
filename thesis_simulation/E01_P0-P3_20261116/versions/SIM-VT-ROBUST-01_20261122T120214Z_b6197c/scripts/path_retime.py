# Minimal adaptation of the frozen VIA_PITCH offline retimer for a different registered A.
from candidate_planning import SOURCE,SPEC,DT,OLD,ORIG,read
import numpy as np
import math
def make_packet(label,plan,cfg):
    src=read(SOURCE);baseline=read(SPEC);policy=dict(original_A=cfg['A'],original_B=cfg['B'])
    vcap=np.array(baseline['limits']['arm_velocity_rad_s']);acap=np.array(baseline['limits']['arm_acceleration_rad_s2'])
    regs=read(OLD/'configs/native_reference_policy.json');control=np.asarray(src['ctrl'])
    pieces=[];samples=[];phases=[];intervals=[]
    def hold(q,n,h): samples.extend([q]*n);phases.extend([h]*n)
    def movement(a,b,T,h):
        a,b=np.asarray(a),np.asarray(b);d=b-a
        count=math.ceil(T/DT-1e-10);t=count*DT;u=np.arange(count)/count
        curve=u**3*(10+u*(-15+6*u));q=a+curve[:,None]*d
        vmax=1.875*abs(d)/t;amax=(10/math.sqrt(3))*abs(d)/t**2
        assert all(vmax<=vcap+1e-10) and all(amax<=acap+1e-10)
        intervals.append(dict(phase=h,begin_index=len(samples),count=count,vmax=vmax.tolist(),amax=amax.tolist(),from_q=a.tolist(),to_q=b.tolist(),T=t))
        samples.extend(q);phases.extend([h]*len(q))
    hold(control[:6],100,'source_hold')
    movement(control[:6],src['qpos'][:6],.5,'transition')
    for i,edge in enumerate(plan['edges']):
        pts=edge['points'];role=edge['goal_role']
        for j,(u,v) in enumerate(zip(pts,pts[1:])):
            dq=np.subtract(v['positions'],u['positions'])
            interval=v['time_from_start_sec']-u['time_from_start_sec']
            if label in ('ORIG','SLOW') and len(pts)==2:
                duration=baseline['stage_intervals']['outbound' if role=='A' else 'return']['scaled_duration_s']
            else:
                duration=max(interval,1.005*np.max(1.875*abs(dq)/vcap),
                    1.005*math.sqrt(np.max((10/math.sqrt(3))*abs(dq)/acap)))
            if label=='SLOW':duration*=policy['slow_scale']
            movement(u['positions'],v['positions'],duration,'move_'+role)
        if role in ('A','B'):hold(np.array(pts[-1]['positions']),667,'hold_'+role)
    q=np.asarray(samples);refs=np.column_stack([q,np.tile(control[6:],(len(q),1))]);phases=np.asarray(phases)
    assert len(refs)<=90001  # at most 180 s of offline design, no historical execution permission
    assert np.array_equal(refs[0],src['ctrl']) and np.all(refs[:,6:]==[-.025,.025])
    assert np.array_equal(q[phases=='hold_A'][0],policy['original_A']) and np.array_equal(q[-1],policy['original_B'])
    assert np.all(np.abs(np.diff(q,axis=0))/DT<=vcap+1e-7) and np.all(np.abs(np.diff(q,n=2,axis=0))/DT**2<=acap+1e-5)
    # Use the archived original byte-exact command rows for the baseline. Reconstructed analytic points have at most roundoff error.
    if label=='ORIG':
        with np.load(ORIG,allow_pickle=False) as f:
            assert len(refs)==len(f['refs']) and np.max(np.abs(f['refs']-refs))<1e-10
            refs=f['refs'];phases=f['phase']
    return refs,phases,intervals

