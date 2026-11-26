"""Outward signed 24-coordinate quadratic forms on distinct exact source vertices, including all cross terms."""
from common import *
import numpy as np
neg=lambda x:np.nextafter(x,-np.inf)
pos=lambda x:np.nextafter(x,np.inf)
def signed_form(zlo,zhi,P):
    lo=np.zeros(zlo.shape[:-1]);hi=lo.copy()
    for i in range(24):
        for j in range(i+1):
            c=P[i,j]*(1 if i==j else 2)
            if c==0:continue
            products=[zlo[...,i]*zlo[...,j],zlo[...,i]*zhi[...,j],zhi[...,i]*zlo[...,j],zhi[...,i]*zhi[...,j]]
            l=neg(np.minimum.reduce(products));u=pos(np.maximum.reduce(products))
            if c<0:u,l=l,u
            lo=neg(lo+neg(c*l));hi=pos(hi+pos(c*u))
    return lo,hi
def main():
    with np.load(C/'interval_transition/finite_states.npz') as f:old=f['frozen']
    with np.load(N/'extended_graph.npz') as f:new=f['states']
    xs=np.concatenate((old,new),axis=1)
    result={};scores=[];final=[]
    for filename in ['design_parameters','quiet_parameters']:
        data=np.load(N/(filename+'.npz'));ref=data['refs'];scale=data['D'];cent=np.tile(data['center'],(247,1));cent[:,0]=ref[:,0]
        diff=xs-cent[:,None];zlo=neg(neg(diff)/scale);zhi=pos(pos(diff)/scale)
        last=None
        for name in (k[:-2] for k in data.files if k.endswith('_P')):
            P=data[name+'_P'];R=data[name+'_gamma_R'][1];shape=hashlib.sha256(P.tobytes()).hexdigest()
            if shape != last:
                all_bounds=[signed_form(a,b,P) for a,b in zip(np.array_split(zlo,8),np.array_split(zhi,8))]
                lower,upper=[np.concatenate(v) for v in zip(*all_bounds)]
            last=shape
            inside=upper<=neg(R*R)
            assert np.all(inside | (lower>pos(R*R)))
            suffix=np.logical_and.accumulate(inside[:,::-1],axis=1)[:,::-1]
            first=np.where(inside.any(axis=1),inside.argmax(axis=1),-1);end=np.where(suffix.any(axis=1),suffix.argmax(axis=1),-1)
            result[name]=inside
            scores.append(dict(candidate=name,rows_ever_entered=int((first>=0).sum()),rows_with_covered_suffix=int((end>=0).sum()),
                inside_at_zero=int(inside[:,0].sum()),latest_first=int(first.max()),latest_suffix=int(end.max()),max_endpoint_fraction=float(pos(np.sqrt(np.maximum(0,upper[:,-1]))/R).max()),
                last_boundary=447,previous_247_reference_rows=int(inside[:,247].sum()),
                reexit_in_recorded_graph=int((inside[:,:-1]&~inside[:,1:]).any(axis=1).sum())))
            if name=='B_policy_scaled':
                np.savez_compressed(T/'selected_membership.npz',contained=inside[:,:248],all_contained=inside,first_entry=first,first_final_suffix=end,
                    upper=upper,lower=lower)
                for i in range(247):
                    final.append(dict(last_reference_row=i,candidate=name,first_entry=int(first[i]),first_final_suffix=int(end[i]),clock_step_s=.002,
                        first_nominal_sim_s=.002*int(first[i]),last_covered_boundary=447,entered_then_stayed_through_end=bool(np.all(inside[i,end[i]:])),
                        original_at_freeze=bool(inside[i,0]),all_time_invariance='UNPROVEN',source='finite native mathematical edges only'))
    np.savez_compressed(T/'candidate_memberships.npz',**result)
    csvout(T/'terminal_reachability_by_prefix.csv',final);csvout(T/'membership_summary.csv',scores)
    dump(T/'finite_fibers.json',dict(selection='provisional B_policy_scaled pending exact positive matrix, domain and eight-axis limit checks',
          rows=247,boundaries=448,P_directions=24,finite_sources={str(p):sha(p) for p in [C/'interval_transition/finite_states.npz',N/'extended_graph.npz',
          N/'quiet_parameters.npz',T/'selected_membership.npz']},mathematical_steps_through_last_index=447))
if __name__=='__main__': main()
