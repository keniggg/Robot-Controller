"""Apply 1/32 scale chosen by independent whole-set analytic bound to original directed full quadratic values."""
from base import *
import numpy as np
def main():
 s=np.load(T/'selected_membership.npz');lo=s['lower'];hi=s['upper'];level=1/1024
 m=hi<=level;assert np.all(m|(lo>level));suffix=np.logical_and.accumulate(m[:,::-1],axis=1)[:,::-1]
 first=np.where(m.any(axis=1),m.argmax(axis=1),-1)
 last=np.where(suffix.any(axis=1),suffix.argmax(axis=1),-1)
 with (T/'membership_A_R32.npz').open('xb') as out:np.savez_compressed(out,contained=m,first_entry=first,first_final_suffix=last)
 table(T/'membership_A_R32_prefix.csv',[dict(row=i,at_freeze=bool(m[i,0]),first_entry=int(a),final_suffix=int(b),hold_200ms_available=bool(b>=0 and 447-b>=100)) for i,(a,b) in enumerate(zip(first,last))])
 save(T/'A_R32_finite.json',dict(r=1/32,at_freeze=int(m[:,0].sum()),finite_entry=int((first>=0).sum()),finite_final_suffix=int((last>=0).sum()),latest_entry=int(first.max()),latest_suffix=int(last.max()),last_boundary=447,finite_candidate_residence_200ms=int(np.sum((last>=0)&(last+100<=447))),source_shape=sha(T/'shapes.npz'),source_directed_quadratics=sha(T/'selected_membership.npz'),reduced_membership=sha(T/'membership_A_R32.npz'),interval_threshold_exact=level,global_native_membership='separate independent branch certificate required'))
if __name__=='__main__':main()
