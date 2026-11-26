"""Directed binary64 replay of sparse inertia solve and non-PGS warmstart selector."""
from base import *
import numpy as np
def dn(x):return float(np.nextafter(float(x),-np.inf))
def up(x):return float(np.nextafter(float(x),np.inf))
def pt(x):return float(x),float(x)
def add(a,b):return dn(a[0]+b[0]),up(a[1]+b[1])
def sub(a,b):return dn(a[0]-b[1]),up(a[1]-b[0])
def mul(a,b):
 vals=[x*y for x in a for y in b];return dn(min(vals)),up(max(vals))
def inv(a):
 assert a[0]>0;return dn(1/a[1]),up(1/a[0])
def div(a,b):return mul(a,inv(b))
def sq(a):return (0. if a[0]<=0<=a[1] else dn(min(x*x for x in a)),up(max(x*x for x in a)))
def widen(a,r):return dn(a[0]-r),up(a[1]+r)
par=[-1,0,1,2,3,4,5,5]
def factor_solve(M,f):
 H=[r[:] for r in M];x=f[:];p=[]
 for k in reversed(range(8)):
  assert H[k][k][0]>1e-15
  p.append(H[k][k][0]);i=par[k]
  while i>=0:
   t=div(H[k][i],H[k][k]);j=i
   while j>=0:
    H[i][j]=sub(H[i][j],mul(H[k][j],t));j=par[j]
   H[k][i]=t;i=par[i]
 for i in reversed(range(8)):
  j=par[i]
  while j>=0:
   x[j]=sub(x[j],mul(H[i][j],x[i]));j=par[j]
 for i in range(8):x[i]=mul(x[i],inv(H[i][i]))
 for i in range(8):
  j=par[i]
  while j>=0:
   x[i]=sub(x[i],mul(H[i][j],x[j]));j=par[j]
 return x,p
def branch(M,f,w,R,ar,a=None,b=None):
 if a is None:a,piv=factor_solve(M,f)
 else:piv=[]
 a0=sub(add(a[6],a[7]),ar) if b is None else b
 w0=sub(add(w[6],w[7]),ar)
 # Native equality use .5*D*jar*jar; interval square is valid with conservative rounding.
 Di=inv(R);cw=mul(pt(.5),mul(Di,sq(w0)));cs=mul(pt(.5),mul(Di,sq(a0)))
 mw=[pt(0.)]*8
 for i in range(8):
  mw[i]=mul(M[i][i],w[i]);j=par[i]
  while j>=0:
   mw[i]=add(mw[i],mul(M[i][j],w[j]));mw[j]=add(mw[j],mul(M[i][j],w[i]));j=par[j]
 for i in range(8):cw=add(cw,mul(pt(.5),mul(sub(mw[i],f[i]),sub(w[i],a[i]))))
 # Protect the equivalent evaluation order for multiplication/addition, dense Jv, and C source regrouping.
 mag=1+max(abs(x) for x in cw+cs)
 return widen(cw,2e-13*mag),widen(cs,2e-13*mag),piv
def main():
 x={(r['quantity'],int(r['i']),int(r['j'])):(float(r['lower']),float(r['upper'])) for r in readrows(T/'warm_model_coefficients.csv')}
 s={(r['form'],r['observable']):r for r in readrows(T/'component_support.csv')};w=[widen((float(s['A','warm'+str(i)]['lower'])/32,float(s['A','warm'+str(i)]['upper'])/32),0.) for i in range(8)]
 # Parent verified native equality/warm sum exact Sterbenz; use conservative inherited scalar errors across original larger set.
 eq=get(sealed(D,'admission/equality_submap_certificate.json'))['native_rounding_error_upper']
 out=[]
 for md,fd in [(0,0),(1e-12,1e-10),(1e-10,1e-8),(1e-8,1e-6),(1e-7,1e-5),(1e-6,1e-4),(1e-5,1e-3)]:
  M=[[widen(x['M',i,j],md) for j in range(8)] for i in range(8)];f=[widen(x['free',i,0],fd) for i in range(8)]
  try:
   cw,cs,piv=branch(M,f,w,widen(x['R',0,0],eq['regularizer']),widen(x['aref',0,0],eq['reference_acceleration_m_s2']))
   out.append(dict(extra_mass_entry_uncertainty=md,extra_free_force_uncertainty=fd,cw_lo=cw[0],cw_hi=cw[1],cs_lo=cs[0],cs_hi=cs[1],min_pivot=min(piv),strict_margin=dn(cs[0]-cw[1]),selector='WARM' if cw[1]<=cs[0] else 'UNKNOWN',scope='conditional universal: native rounded qM and smooth force must fit postulated real coefficient bands'))
  except AssertionError:out.append(dict(extra_mass_entry_uncertainty=md,extra_free_force_uncertainty=fd,cw_lo=None,cw_hi=None,cs_lo=None,cs_hi=None,min_pivot=None,strict_margin=None,selector='UNKNOWN',scope='factor pivot not certified'))
 table(T/'warm_selector_transfer.csv',out)
 src=C.parent/'SIM-VT-ROBUST-06B_20261124T045009Z_1f3921/native_discrete_model/upstream_3.2.3/src/engine'
 save(T/'warm_selector_conditional.json',dict(full_set='A_R/32 across frozen fibers',source_model='mass and free-force stage real correlated Taylor, marginal enclosure then native sparse LDL and cost propagation',full_native=False,conditions=['stored qM and qfrc_smooth globally within specified per-entry perturbation of real representation','original no simple DOF shortcut and one bilateral equality','original frozen binary and round-to-nearest'],native_scalar_errors=eq,model_code_hashes={name:sha(src/name) for name in ['engine_core_smooth.c','engine_forward.c','engine_support.c','engine_core_constraint.c']},table_sha=sha(T/'warm_selector_transfer.csv'),known_gap='full-domain native CRB and recursive bias/forward kinematics coefficient error; Newton successor inclusion independent of selector'))
if __name__=='__main__':main()
