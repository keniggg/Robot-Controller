"""Outward LDL, 48D Young inequality, supports for arm, sliders, warmstart and all coupled metrics."""
from base import *
import sys
import numpy as np
sys.path.insert(0,str(D/'nonlinear_invariance'))
from schur_verify import iv,n,lo,hi,ldl,ivmat,norm_support
def proof(P,W,AI,rho):
 pi=ivmat(P);wi=ivmat(W);l,p=ldl(pi);g=AI.T*pi;d=rho**2*pi-g*AI;h=iv.matrix(48)
 for i in range(24):
  for j in range(24):
   h[i,j]=d[i,j];h[i+24,j]=-g[j,i];h[i,j+24]=-g[i,j];h[i+24,j+24]=wi[i,j]-pi[i,j]
 _,s=ldl(h);_,qp=ldl(d);return l,p,dict(pivot_P=min(map(lo,p)),pivot_loss=min(map(lo,qp)),pivot_48=min(map(lo,s)))
def main():
 f=np.load(T/'shapes.npz');ds=list(map(n,f['D']));a=ivmat(f['A'])
 ai=iv.matrix([[a[i,j]*ds[j]/ds[i] for j in range(24)] for i in range(24)])
 rho=n(float(f['A_rho']));xc=f['center']
 pol=get(sealed(D,'settling_criteria/policy.json'));dom=get(sealed(C,'geometry_binding/local_safe_domain.json'))
 caps=np.minimum(xc[:8]-dom['lower'],np.asarray(dom['upper'])-xc[:8]);caps[0]=min(f['refs'][:,0].min()-dom['lower'][0],dom['upper'][0]-f['refs'][:,0].max())
 units=np.eye(24)
 defs=[('q'+str(i),units[i],caps[i]) for i in range(8)]+[('v'+str(i),units[8+i],v) for i,v in enumerate(pol['arm_speed_rad_s']+pol['finger_speed_m_s'])]+[('warm'+str(i),units[16+i],None) for i in range(8)]
 defs += [('common_v',(units[14]+units[15])/2,pol['common_speed_m_s']),('diff_v',(units[15]-units[14])/2,pol['differential_speed_m_s']),('relative_slide_v',units[15]-units[14],pol['relative_slider_speed_m_s']),('equality_q',units[6]+units[7],pol['coupling_residual_m']),('diff_q',(units[7]-units[6])/2,None),('common_q',(units[7]+units[6])/2,None)]
 defs += [('peak_to_peak_q'+str(i),2*units[i],v) for i,v in enumerate(pol['maximum_drift_by_axis'])]
 all=[];forms={}
 for key in [k[:-2] for k in f.files if k.endswith('_P')]:
  l,p,checks=proof(f[key+'_P'],f[key+'_W'],ai,rho)
  r=n(float(f['B_R']) if key.startswith('B_') else 1.)
  checks.update(radius=hi(r),defect_budget=lo((1-rho**2)*r*r),qvwarmsize=24,shape_sha256=sha(T/'shapes.npz'))
  forms[key]=checks
  for name,vec,cap in defs:
   rad=r*norm_support(l,p,[n(v)*d for v,d in zip(vec,ds)])
   offset=sum(n(v)*n(x) for v,x in zip(vec,xc)) if name in ['equality_q','common_q','diff_q'] else n(0)
   b=max(abs(lo(offset-rad)),abs(hi(offset+rad)))
   all.append(dict(form=key,observable=name,lower=lo(offset-rad),upper=hi(offset+rad),radius_upper=hi(rad),limit=None if cap is None else float(cap),pass_support=None if cap is None else b<=cap))
  print(key,checks,flush=True)
 table(T/'component_support.csv',all)
 out=T/'terminal_candidate_certificates'
 save(out/'A_linear.json',dict(forms={'A':forms['A']},obligation='e^T W e <= 1-rho^2 for native e=F(x)-xc-A(x-xc), all fibers including drift and binary effects',P_symmetry=bool(np.array_equal(f['A_P'],f['A_P'].T))))
 save(out/'B_linear.json',dict(forms={k:v for k,v in forms.items() if k=='A' or k.startswith('B_')},obligation='every coupled quadratic Schur condition must hold on simultaneous intersection',full_matrices=True))
 lev=f['phase_level'];rows=[]
 for i in range(151):
  j=min(i+1,150);bd=n(lev[j])**2-rho**2*n(lev[i])**2
  assert lo(bd)>0
  rows.append(dict(source_index=i,target_index=j,r_source=lev[i],r_target=lev[j],required_W_defect_upper=lo(bd)))
 table(out/'C_all_transitions.csv',rows)
 save(out/'C_linear.json',dict(forms={'A':forms['A']},stages=[0,50,100,150],source_checks=len(rows),min_complete_conditional_cost=min(x['required_W_defect_upper'] for x in rows),obligation='exact source radius at k gives target radius k+1 under listed full-state Schur bound; last maps to itself; all transitions required'))
 save(out/'D_linear.json',dict(forms={'D':forms['D']},cap_proof='V0<=1, t=bz/sigma, u=P^-1 b/sigma; |t|<=1, (z+-u/5)^T P(z+-u/5)=V0+1/25+-2t/5. t<=1/20 or t>=-1/20 implies shifted norm <=53/50. Both caps contain center; union equals original whole 24D ellipsoid. Sign guard independently evaluated on successor. Any transition may remain in the same cap.',native_obligation='two independent successor tests per source region; sign of successor chooses region in one mathematical edge only if global V0 bound proved',center_common_support=next(r['radius_upper'] for r in all if r['form']=='D' and r['observable']=='equality_q')))
if __name__=='__main__':main()
