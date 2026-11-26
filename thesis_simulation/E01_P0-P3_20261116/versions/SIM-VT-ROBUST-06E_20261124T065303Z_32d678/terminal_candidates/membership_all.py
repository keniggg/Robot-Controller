"""Directed membership for four candidate families across every archived graph vertex."""
from base import *
import sys
import numpy as np
sys.path.insert(0,str(D/'nonlinear_invariance'))
from membership import signed_form,neg,pos
def idx(x):
 return np.where(x.any(axis=1),x.argmax(axis=1),-1)
def main():
 old=sealed(C,'interval_transition/finite_states.npz');ext=sealed(D,'nonlinear_invariance/extended_graph.npz')
 with np.load(old) as a, np.load(ext) as b: xs=np.concatenate([a['frozen'],b['states']],axis=1)
 with np.load(T/'shapes.npz') as f:
  cent=np.tile(f['center'],(247,1));cent[:,0]=f['refs'][:,0];d=f['D']
  zl=neg(neg(xs-cent[:,None])/d);zu=pos(pos(xs-cent[:,None])/d);hub={};bounds={};out={}
  for key in [k for k in f.files if k.endswith('_P')]:
   lo,hi=(np.concatenate(parts) for parts in zip(*[signed_form(a,b,f[key]) for a,b in zip(np.array_split(zl,8),np.array_split(zu,8))]));bounds[key]=(lo,hi)
  def inside(key,r):
   lo,hi=bounds[key];ok=hi<=neg(r*r);assert np.all(ok|(lo>pos(r*r))),key;return ok
  hub['A']=inside('A_P',1.)
  hub['B']=hub['A'].copy()
  for key in [k for k in bounds if k.startswith('B_')]:hub['B'] &= inside(key,float(f['B_R']))
  hub['C']=inside('A_P',float(f['phase_level'][-1]))
  hub['D']=inside('D_P',1.)
  # C transition diagnostics at each archived vertex relative to first entry in outer level.
  start=idx(hub['A']);age=np.arange(xs.shape[1])[None,:]-start[:,None]
  levels=f['phase_level'][np.clip(age,0,150)]
  active=(age>=0);phase_ok=inside('A_P',levels)
  first_finite_exit=[]
  for i in range(len(start)):first_finite_exit.append(bool(np.any(active[i]&~phase_ok[i])))
  out.update(phase_C_schedule_ok=phase_ok&active)
  # D region geometry: squared-shift identity implies redundancy of shifted norm if signed guard is true.
  # Derive strict guard outer endpoints using certified interval for sigma once; archived states are far from ties.
  from schur_verify import iv,ivmat,ldl,n,lo as ivlo,hi as ivhi,norm_support
  lp,p=ldl(ivmat(f['D_P']));b=[n(k) for k in f['D_common_vector']];s=norm_support(lp,p,b)
  # Numerator is qL+qR minus equilibrium sum. Addition and subtraction each directed.
  residual_lo=neg(neg(xs[:,:,6]-cent[:,None,6])+neg(xs[:,:,7]-cent[:,None,7]))
  residual_hi=pos(pos(xs[:,:,6]-cent[:,None,6])+pos(xs[:,:,7]-cent[:,None,7]))
  overlap_l=ivlo(s/20);overlap_u=ivhi(s/20)
  left=residual_hi<=overlap_l;right=residual_lo>=-overlap_l
  assert np.all(left | (residual_lo>overlap_u)) and np.all(right | (residual_hi<-overlap_u))
  out.update(D_left=hub['D']&left,D_right=hub['D']&right)
  assert np.array_equal(hub['D'],out['D_left']|out['D_right'])
  rows=[];per=[]
  for key,mask in hub.items():
   fe=idx(mask);suf=idx(np.logical_and.accumulate(mask[:,::-1],axis=1)[:,::-1])
   rows.append(dict(candidate=key,at_freeze=int(mask[:,0].sum()),prefix_ever=int((fe>=0).sum()),prefix_sustained_finite=int((suf>=0).sum()),latest_entry=int(fe.max()),latest_suffix=int(suf.max()),finite_reexit_prefixes=int(np.any(mask[:,:-1]&~mask[:,1:],axis=1).sum()),
       phase_schedule_violations=sum(first_finite_exit) if key=='C' else '',D_overlap_states=int(np.sum(out['D_left']&out['D_right'])) if key=='D' else ''))
   for i in range(247):per.append(dict(candidate=key,last_reference_row=i,at_freeze=bool(mask[i,0]),first_entry=int(fe[i]),first_final_suffix=int(suf[i]),last_boundary=447))
  with (T/'all_membership.npz').open('xb') as o:np.savez_compressed(o,**hub,**out)
  with (T/'selected_membership.npz').open('xb') as o:np.savez_compressed(o,contained=hub['A'],first_entry=idx(hub['A']),first_final_suffix=idx(np.logical_and.accumulate(hub['A'][:,::-1],axis=1)[:,::-1]),lower=bounds['A_P'][0],upper=bounds['A_P'][1])
  table(T/'membership_summary.csv',rows);table(T/'membership_by_prefix.csv',per)
  save(T/'membership_identity.json',dict(shape=sha(T/'shapes.npz'),sources={str(p):sha(p) for p in [old,ext]},selected_membership=sha(T/'selected_membership.npz'),shape_247_448=True,preselected_candidate='A',edges='finite source graph only'))
if __name__=='__main__':main()
