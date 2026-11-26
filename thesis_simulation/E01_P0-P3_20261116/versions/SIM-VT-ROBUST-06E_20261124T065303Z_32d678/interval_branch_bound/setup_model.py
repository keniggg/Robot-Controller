"""Build verified enclosing ellipsoid generators and transcendental rotation constants."""
from pathlib import Path
import sys, math
import numpy as np, mpmath as mp
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'audit'))
from io06e import *
from fractions import Fraction as F
mp.iv.dps=72
iv=mp.iv
def exact(x):
 f=F(float(x));return iv.mpf(f.numerator)/iv.mpf(f.denominator)
def ldl_min(H):
 n=H.rows;v=[None]*n;L=iv.eye(n)
 for i in range(n):
  v[i]=H[i,i]-sum(L[i,k]**2*v[k] for k in range(i))
  assert v[i].a>0,('unverified generator coverage',i,v[i])
  for j in range(i+1,n):
   L[j,i]=(H[j,i]-sum(L[j,k]*v[k]*L[i,k] for k in range(i)))/v[i]
 return float(min(float(x.a) for x in v))
def endpoint(a):return [float(np.nextafter(float(a.a),-np.inf)),float(np.nextafter(float(a.b),np.inf))]
def rot(vals):
 w,x,y,z=map(exact,vals);s=w*w+x*x+y*y+z*z
 return [[endpoint(t) for t in row] for row in [[1-2*(y*y+z*z)/s,2*(x*y-z*w)/s,2*(x*z+y*w)/s],[2*(x*y+z*w)/s,1-2*(x*x+z*z)/s,2*(y*z-x*w)/s],[2*(x*z-y*w)/s,2*(y*z+x*w)/s,1-2*(x*x+y*y)/s]]]
def prepare(key,srcfile,pk,wk,rad,gam):
 with np.load(srcfile) as f:
  P=f[pk];W=f[wk];D=f['D'];A=f['A'];cent=f['center'];R0=float(rad(f));rho=float(gam(f))
 G=D[:,None]*np.linalg.inv(np.linalg.cholesky(P).T)*R0
 a=G[6]+G[7];u=a/np.linalg.norm(a);v=u.copy();v[0]-=1;Q=np.eye(24)-2*np.outer(v,v)/np.dot(v,v)
 G=G@Q*(1.+1e-8)
 G[7,1:]=-G[6,1:]
 L=iv.matrix([[exact(G[i,j])/exact(D[i]) for j in range(24)] for i in range(24)])
 p=iv.matrix([[exact(x) for x in r] for r in P])
 cert=ldl_min(L.T*p*L-iv.eye(24)*exact(R0)**2)
 m=get(R/'nonlinear_invariance/compiled.json');eq=np.array(m['center'])
 assert m['parent']==[-1,0,1,2,3,4,5,5] and m['axis'][0]==[0.,0.,1.] and m['gravity'][:2]==[0.,0.] and m['quat'][0]==[1.,0.,0.,0.] and m['q0']==[0.]*8
 counts=[]
 def append(v):counts.extend(np.asarray(v).ravel().tolist())
 append(m['parent']);append(m['axis']);append(m['pos']);append(m['ipos']);append(m['mass']);append(m['inertia'])
 for k in ['quat','iquat']:append([rot(x) for x in m[k]])
 # Real kinematics have vertical base axis and gravity, hence M and bias are invariant to global yaw.
 # Use the actual reference-row yaw as center conceptually, but compute the analytic recursion at yaw zero.
 for j in range(6):
  ang=exact(0. if j==0 else eq[j])
  append(endpoint(iv.sin(ang)));append(endpoint(iv.cos(ang)))
 for v0 in [m['gravity'],m['gains'],m['damps'],eq,m['reference'],m['eq_solimp'][0],m['eq_solref'][0],m['diag'],m['timestep'],G,D,A,W,R0,rho]:append(v0)
 file='interval_branch_bound/model_'+key+'.dat'
 with (R/file).open('x') as fp:fp.write('\n'.join(format(x,'.17g') for x in counts)+'\n')
 return dict(candidate=key,from_file=str(srcfile),sha256=sha(srcfile),text=sha(R/file),minimum_verified_positive_generator_pivot=cert,
             ellipsoid_covered_by_generator_ball=True,common_generator_coefficient_m=float(G[6,0]+G[7,0]),symmetric_finger_cancellation_exact=True,
             center_sum_m=float(eq[6]+eq[7]),radius=R0,rho=rho,common_physical_bounds=endpoint(exact(eq[6])+exact(eq[7])+iv.mpf([-1,1])*(exact(G[6,0])+exact(G[7,0]))))
if __name__=='__main__':
 d=prepare('D',src('D','nonlinear_invariance/quiet_parameters.npz'),'B_policy_scaled_P','B_policy_scaled_W',lambda f:f['B_policy_scaled_gamma_R'][1],lambda f:f['B_policy_scaled_gamma_R'][0])
 a=prepare('A',R/'terminal_candidates/shapes.npz','A_P','A_W',lambda f:f['A_R'],lambda f:f['A_rho'])
 put('interval_branch_bound/generators.json',[d,a])
