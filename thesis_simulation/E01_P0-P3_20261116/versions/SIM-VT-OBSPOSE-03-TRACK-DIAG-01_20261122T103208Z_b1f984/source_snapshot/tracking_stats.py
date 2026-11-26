"""Recompute the fixed, within-trial tracking diagnostics from aligned, hash-checked feedback."""
from pathlib import Path
import csv
import json
import numpy as np

ROOT = Path(__file__).resolve().parents[1]
OUT = ROOT / "tracking"
PARENT = ROOT.parent / "SIM-VT-OBSPOSE-03_20261122T093211Z_dc1228"
def write_table(name, rows):
    with (OUT / name).open("x", newline="") as f:
        w=csv.DictWriter(f,fieldnames=list(rows[0]))
        w.writeheader()
        w.writerows(rows)
def first_or_none(indices):
    return int(indices[0]) if len(indices) else None
def describe(idx, err, source, clock):
    column_names="mean rms p05_signed p50_signed p95_signed p99_signed p95_abs p99_abs signed_min signed_max max_abs n_pos n_neg n_zero positive_min positive_max negative_min negative_max peak_step peak_source_step peak_sim_time_s first_half_recovery_step first_half_recovery_sim_s last_error".split()
    if len(idx)==0: return dict.fromkeys(column_names)
    x=err[idx]; pos=x[x>0]; neg=x[x<0]; j=np.argmax(abs(x)); peak=idx[j]
    r=first_or_none(idx[(idx>peak)&(abs(x)<=abs(x[j])/2)])
    values=[x.mean(),np.sqrt(np.mean(x*x)),*np.percentile(x,[5,50,95,99]),*np.percentile(abs(x),[95,99]),x.min(),x.max(),abs(x[j]),len(pos),len(neg),len(x)-len(pos)-len(neg),min(pos,default=None), max(pos,default=None), min(neg,default=None), max(neg,default=None), peak,source[peak],clock[peak],r,clock[r] if r is not None else None,x[-1]]
    return dict(zip(column_names,values))
def lag_row(idx, actual, reference, threshold, delta):
    n=len(idx); W=min(250,(n-1)//4) if n else 0
    base=dict(window_samples=W,trimmed_n=max(0,n-2*W),ref_spread=None,actual_spread=None,best_lag_steps=None,best_lag_s=None,zero_corr=None,best_corr=None,correlation_gain=None,near_min_lag_s=None,near_max_lag_s=None,near_count=None,optimum_at_edge=None,state="NO_SAMPLES")
    if not n:return base
    k=idx[W:n-W] if W else idx; x=actual[k]; dx=x-x.mean(); xnorm=np.linalg.norm(dx)
    base.update(ref_spread=np.ptp(reference[idx]),actual_spread=np.ptp(actual[idx]))
    if W==0 or min(base["ref_spread"],base["actual_spread"])<threshold or xnorm==0:
        base["state"]="LOW_EXCITATION";return base
    rr=[]
    for l in range(-W,W+1):
        y=reference[k-l]; dy=y-y.mean(); yn=np.linalg.norm(dy)
        rr.append(float(dx@dy/(xnorm*yn)) if yn>0 else np.nan)
    rr=np.array(rr);q=np.nanargmax(rr);lag=q-W
    admissible=np.flatnonzero(rr>=rr[q]-delta)-W
    return dict(base,best_lag_steps=lag,best_lag_s=lag*.002,zero_corr=rr[W],best_corr=rr[q],correlation_gain=rr[q]-rr[W],near_min_lag_s=min(admissible)*.002,near_max_lag_s=max(admissible)*.002,near_count=len(admissible),optimum_at_edge=abs(lag)==W,state="SEARCH_EDGE" if abs(lag)==W else ("PLATEAU_MULTIPLE_LAGS" if len(admissible)>1 else "RESOLVED_WITHIN_GRID"))
def main():
    z=np.load(OUT/'joint_feedback.npz',allow_pickle=False)
    proto=json.loads((ROOT/'configs/tracking_protocol.json').read_bytes())
    spec=json.loads((PARENT/'plans/native_formal_reference.json').read_bytes())
    model=json.loads((OUT/'compiled_servo.json').read_bytes());dt=spec["dt_s"]
    steps=z['local_step']; phase=z['phase']; t=z['sim_time']; src=z['source_step']; names=z['names']; e=z['error']; q=z['q_native']; v=z['qvel']; c=z['ctrl']; F=z['force']
    all_idx=steps[1:];assert len(all_idx)==22835 and dt==.002
    phases=("source_hold","transition","move_A","hold_A","move_B","hold_B")
    groups={'all':all_idx,**{p:all_idx[phase[1:]==p] for p in phases}}
    stage=spec["stage_intervals"]["outbound"];progress=(steps-stage["start_step"])/(stage["end_exclusive_step"]-stage["start_step"])
    for i in range(4):
        groups["move_A_q%d"%(i+1)]=steps[(phase=="move_A")&(progress>=i/4)&(progress<(i+1)/4)]
    desc=[]; crosses=[]; rates=[]; lags=[]; end=[]; servo=[]; proof=[]
    for p,idx in groups.items():
        for j,name in enumerate(names):
            key=dict(group=p,joint=name,n=len(idx),position_unit="rad" if j<6 else "m")
            desc.append(dict(key,**describe(idx,e[:,j],src,t)))
            for measure in ("v_ref","qvel","a_ref","a_actual","jerk_ref"):
                a=z[measure][:,j]; valid=idx[np.isfinite(a[idx])]; peak=int(valid[np.argmax(abs(a[valid]))]) if len(valid) else None
                rates.append(dict(key,measure=measure,finite_n=len(valid),min=min(a[valid],default=None),max=max(a[valid],default=None),max_abs=abs(a[peak]) if peak is not None else None,peak_step=peak,peak_sim_s=t[peak] if peak is not None else None))
            if j>=6 or p not in ("all",*phases):continue
            if len(idx):
                for mode in ("absolute","change_from_phase_boundary"):
                    baseline=0 if mode=="absolute" else e[max(0,idx[0] if p!="all" else 0),j]
                    for deg in proto['bands']['bounds']:
                        inside=np.abs(e[idx,j]-baseline)>np.deg2rad(deg)
                        onset=inside & ~np.r_[False,inside[:-1]]
                        returns=(~inside) & np.r_[False,inside[:-1]]
                        first=first_or_none(idx[onset]); rec=first_or_none(idx[returns])
                        sustained=int(idx[returns][-1]) if returns.any() and not inside[-1] else None
                        crosses.append(dict(key,mode=mode,baseline_rad=baseline,threshold_deg=deg,first_flagged_step=first,first_flagged_sim_s=t[first] if first is not None else None,first_flagged_relative_s=first*dt if first is not None else None,first_return_step=rec,first_return_sim_s=t[rec] if rec is not None else None,last_sustained_return_step=sustained,excursion_count=int(onset.sum()),flagged_samples=int(inside.sum()),flagged_s_sim=inside.sum()*dt,flagged_at_first_sample=bool(inside[0]),right_censored=bool(inside[-1])))
            if p in phases:
                lags.append(dict(key,**lag_row(idx,v[:,j],z['v_ref'][:,j],proto['lag']['low_excitation_spread_rad_s'],proto['lag']['correlation_plateau_delta'])))
    for j,act in enumerate(model['actuators']):
        kp,kv=act['kp'],act['kv']; out=F[1:,j]; cmd=c[1:,j]; fL,fH=act['forcerange']; cL,cH=act['ctrlrange']
        at=lambda a,b: np.isclose(a,b,atol=1.e-9*max(1,abs(b)),rtol=0)
        post=kp*(cmd-q[1:,j])-kv*v[1:,j]; pre=kp*(cmd-q[:-1,j])-kv*v[:-1,j]
        servo.append(dict(joint=names[j],unit=act['force_unit'],n=len(out),kp=kp,kv=kv,ctrl_low=cL,ctrl_high=cH,ctrl_lower_count=int(at(cmd,cL).sum()),ctrl_upper_count=int(at(cmd,cH).sum()),ctrl_outside_count=int(((cmd<cL)|(cmd>cH)).sum()),force_low=fL,force_high=fH,force_min=out.min(),force_max=out.max(),force_max_abs_fraction=max(abs(out))/max(abs(fL),abs(fH)),force_lower_saturated_count=int(at(out,fL).sum()),force_upper_saturated_count=int(at(out,fH).sum()),whole_trace_force_minus_post_law_max_abs=max(abs(out-post)),whole_trace_force_minus_pre_law_max_abs=max(abs(out-pre))))
        for k in sorted(set([0,1,99,100,349,350,351,len(steps)-2,len(steps)-1]+[int(idx[-1]) for idx in groups.values() if len(idx)])):
            end.append(dict(local_step=k,source_step=src[k],sim_time_s=t[k],elapsed_time_s=k*dt,phase=phase[k],joint=names[j],q_ref=c[k,j],q_actual=q[k,j],error=e[k,j],v_actual=v[k,j],v_ref=z["v_ref"][k,j],output=F[k,j]))
    for seg in spec['trajectory_segments']:
        for j in range(6):
            proof.append(dict(segment=seg["phase"],joint=names[j],duration_s=seg['hi_s']-seg['lo_s'],analytic_vbound_rad_s=seg['velocity_bound_rad_s'][j],original_vlimit_rad_s=spec['limits']['arm_velocity_rad_s'][j],analytic_abound_rad_s2=seg['acceleration_bound_rad_s2'][j],original_alimit_rad_s2=spec['limits']['arm_acceleration_rad_s2'][j]))
    for k,rows in [('joint_error_summary',desc),('threshold_events',crosses),('kinematic_rate_summary',rates),('lag_diagnosis',lags),('servo_output',servo),('phase_boundaries',end),('planned_derivative_bounds',proof)]:write_table(k+'.csv',rows)
    print({k:len(v) for k,v in groups.items()})
if __name__=="__main__":main()