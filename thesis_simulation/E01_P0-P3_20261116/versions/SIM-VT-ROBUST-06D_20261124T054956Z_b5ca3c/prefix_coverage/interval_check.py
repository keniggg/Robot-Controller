"""Verify the actual finite diagnostic predicate using outward bounds on successive q,v intervals."""
import sys
from pathlib import Path
ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT/'settling_criteria'))
from common import *
import numpy as np
def up(x):return np.nextafter(x,np.inf)
def down(x):return np.nextafter(x,-np.inf)
def absbound(lo,hi):return np.maximum(abs(lo),abs(hi))
def main():
    policy=read(ROOT/'settling_criteria/policy.json')
    logs=[json.loads(x) for x in (ROOT/'prefix_coverage/raw_subcases.jsonl').read_bytes().splitlines()]
    with np.load(sealed(C,'interval_transition/finite_states.npz')) as x,np.load(sealed(C,'interval_transition/finite_enclosures.npz')) as e,np.load(sealed(C,'interval_transition/inflight_extra.npz')) as z:
        initial=x['frozen'][:,0,:]; later=np.concatenate([e['frozen'],z['enclosures'][:,None]],axis=1)
        qlo=np.concatenate([initial[:,None,:8],later[...,0]],axis=1)
        qhi=np.concatenate([initial[:,None,:8],later[...,1]],axis=1)
        vlo=np.concatenate([initial[:,None,8:16],later[...,2]],axis=1)
        vhi=np.concatenate([initial[:,None,8:16],later[...,3]],axis=1)
    # Division by 0.002 s equals multiplication by integer 500 exactly in real arithmetic.
    fdlo=down(down(qlo[:,1:]-qhi[:,:-1])*500);fdhi=up(up(qhi[:,1:]-qlo[:,:-1])*500)
    slo=np.minimum(vlo[:,1:],fdlo);shi=np.maximum(vhi[:,1:],fdhi)
    ab=absbound(slo,shi)
    common=absbound(down(down(slo[...,6]+slo[...,7])*.5),up(up(shi[...,6]+shi[...,7])*.5))
    opening=absbound(down(slo[...,7]-shi[...,6]),up(shi[...,7]-slo[...,6]))
    modal=up(opening*.5)
    residual=absbound(down(qlo[...,6]+qlo[...,7]),up(qhi[...,6]+qhi[...,7]))
    spans=np.asarray(policy['maximum_drift_by_axis'])
    out=[]
    for r in logs:
        j=r['last_reference_row'];off=r['freeze_native_offset'];s=r['hold_start_boundary'];h=r['diagnostic_end_boundary']
        assert r['conditional_result']=='PASS' and h-s==100 and r['arm_dwell_boundary']==r['finger_dwell_boundary']==off+100
        period=slice(off,h);allq=slice(off,h+1)
        # Explicit max-min over the full dwell window and the separately scored hold window.
        def span(a,b):return up(qhi[j,a:b+1].max(axis=0)-qlo[j,a:b+1].min(axis=0))
        ds=span(off,off+100);hs=span(s,h)
        mx=ab[j,period].max(axis=0)
        checks=[(mx<=policy['arm_speed_rad_s']+policy['finger_speed_m_s']).all(),
              common[j,period].max()<=policy['common_speed_m_s'],modal[j,period].max()<=policy['differential_speed_m_s'],
              opening[j,period].max()<=policy['relative_slider_speed_m_s'],residual[j,allq].max()<=policy['coupling_residual_m'],
              (ds<=spans).all(),(hs<=spans).all()]
        assert all(checks),r
        out.append(dict(branch_index=r['branch_index'],offset=off,last_reference_row=j,
            peak_arm_speed_upper_rad_s=float(mx[:6].max()),peak_finger_speed_upper_m_s=float(mx[6:].max()),
            common_speed_upper_m_s=float(common[j,period].max()),differential_speed_upper_m_s=float(modal[j,period].max()),
            slider_difference_speed_upper_m_s=float(opening[j,period].max()),linkage_residual_upper_m=float(residual[j,allq].max()),
            dwell_arm_span_upper_rad=float(ds[:6].max()),dwell_finger_span_upper_m=float(ds[6:].max()),
            hold_arm_span_upper_rad=float(hs[:6].max()),hold_finger_span_upper_m=float(hs[6:].max()),passed=True))
    table('prefix_coverage/986_predicate_intervals.csv',out)
    dump('prefix_coverage/finite_predicate_certificate.json',dict(timing_subcases=len(out),all_pass=True,
         mathematical_membership_only=True,dt_seconds_exact='1/500',interval_source=sha(C/'interval_transition/finite_enclosures.npz'),
         rule_hash=sha(ROOT/'settling_criteria/policy.json'),raw_replay_sha=sha(ROOT/'prefix_coverage/raw_subcases.jsonl'),
         witness_table_sha=sha(ROOT/'prefix_coverage/986_predicate_intervals.csv'),
         global_maximum_upper={key:max(x[key] for x in out) for key in out[0] if '_upper_' in key},
         physical_integrations=0))
if __name__=='__main__':main()
