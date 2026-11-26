"""Construct four full-state candidates for fixed reference fibers. All control/governor reads are immutable."""
from base import *
import numpy as np
def design():
 old=sealed(D,'nonlinear_invariance/quiet_parameters.npz')
 with np.load(old,allow_pickle=False) as x:
  scale=x['D'];jac=x['A'];refs=x['refs'];center=x['center'];Pold=x['B_policy_scaled_P'];Wold=x['B_policy_scaled_W']
 policy=get(sealed(D,'settling_criteria/policy.json'))
 config=get(T/'settings.json');alpha=config['discount'];rho=config['rho']
 vlim=np.r_[policy['arm_speed_rad_s'],policy['finger_speed_m_s']]
 dlim=np.r_[.5*np.array(policy['maximum_drift_by_axis']),vlim,vlim/.002]
 S=np.diag(scale/dlim);As=jac*scale[None,:]/scale[:,None]
 forms={}
 def quadratic(*rows):return sum(np.outer(r,r) for r in rows)
 arm=quadratic(*S[:6],*S[8:14])
 common=quadratic((S[6]+S[7])/np.sqrt(2.),(S[14]+S[15])/np.sqrt(2.))
 diff=quadratic((S[6]-S[7])/np.sqrt(2.),(S[14]-S[15])/np.sqrt(2.))
 warm=quadratic(*S[16:])
 eq=quadratic((S[6]+S[7])/np.sqrt(2.),(S[14]+S[15])/np.sqrt(2.),(S[22]+S[23])/np.sqrt(2.))
 Q=S.T@S+3*eq
 def form(q):
  a=As/alpha;p=q.copy()
  for _ in range(16):
   p+=a.T@p@a;a=a@a
   if np.linalg.norm(a,2)<1e-15:break
  p=(p+p.T)/2
  lhs=rho**2*p-As.T@p@As
  w=p+p@As@np.linalg.solve((lhs+lhs.T)/2,As.T@p)
  return p,(w+w.T)*.515+np.eye(24)
 P,W=form(Q)
 forms.update(A_P=P,A_Q=Q,A_W=W,A_R=np.array(1.),A_rho=np.array(rho),D=scale,A=jac,As=As,refs=refs,center=center,
    D_P=Pold,D_W=Wold,phase_level=.9975**np.arange(151),B_R=.9)
 for name,q in [('arm',arm),('common',common),('diff',diff),('warm',warm),('constraint',eq)]:
  pb,wb=form(q+Q/256)
  forms['B_'+name+'_P']=pb;forms['B_'+name+'_W']=wb;forms['B_'+name+'_Q']=q+Q/256
 # Common displacement coordinate t=c'z in original unit metric; choose floating c and vectors
 # for numeric witnesses. Certificates use exact rational c, P^-1 c and the root normalization.
 c=np.zeros(24);c[6:8]=scale[6:8]
 sol=np.linalg.solve(Pold,c);rad=np.sqrt(c@sol)
 forms.update(D_common_vector=c,D_direction=sol/rad,D_common_support=rad,D_offset=.2,D_overlap=.05,D_shifted_R2=1.06)
 with (T/'shapes.npz').open('xb') as out:np.savez_compressed(out,**forms)
 save(T/'shape_identity.json',dict(shapes_sha256=sha(T/'shapes.npz'),baseline=sha(old),policy=sha(D/'settling_criteria/policy.json'),
    config=sha(T/'settings.json'),coords='z=(x-xc)/D; numeric As coefficients have rounding, proof recomputes exact D^-1 A D',radius=1.,keys=list(forms),physical_steps=0))
if __name__=='__main__':design()
