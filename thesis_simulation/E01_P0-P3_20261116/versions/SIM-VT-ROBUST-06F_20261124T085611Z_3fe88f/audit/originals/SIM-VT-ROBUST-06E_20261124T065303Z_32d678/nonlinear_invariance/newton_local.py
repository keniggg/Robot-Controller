"""Enclose native warm, dense Newton, accepted quadratic line search, implicitfast tail.
Each query quantifies a nonzero 8-D warmstart box. q,v and the frozen reference are fixed.
"""
from pathlib import Path
import sys,json,math
R=Path(__file__).resolve().parents[1];sys.path.insert(0,str(R/'audit'))
from io06e import *
source=src('C','interval_transition/static_map.py')
sys.path.insert(0,str(source.parent));import static_map as sm
sys.path.insert(0,str(Path(__file__).resolve().parent));from boxes import *
tail=src('B','interval_transition/first_boundary.py')
sys.path.insert(0,str(tail.parent));import first_boundary as fb
f=np.load(R/'terminal_candidates/shapes.npz');P=f['A_P'];D=f['D'];cent=f['center'];ref=f['refs']
def negbox(a):return -a[1],-a[0]
def mat(M,x):return [dot([pt(v) for v in row],x) for row in M]
def norm(x):
 lo=sum((min(abs(l),abs(h)) if l*h>0 else 0.)**2 for l,h in x)
 hi=sum(mag(a)**2 for a in x)
 return dn(math.sqrt(max(0,lo))*(1.-2e-14)),up(math.sqrt(hi)*(1+2e-14)+1e-300)
def chsol(L,g):
 z=list(g)
 for i in range(8):
  if i:z[i]=sub(z[i],dot([pt(t) for t in L[i,:i]],z[:i]))
  z[i]=div(z[i],pt(L[i,i]))
 for i in reversed(range(8)):
  for j in range(i+1,8):z[i]=sub(z[i],mul(pt(L[j,i]),z[j]))
  z[i]=div(z[i],pt(L[i,i]))
 return [negbox(s) for s in z]
def calc(row,q,v,w,rad,xc):
 u=sm.seed.copy();u[:33]=np.r_[0.,q,v,w,ref[row]]
 d=sm.mj.MjData(sm.m);sm.mj.mj_setState(sm.m,d,u,8191);sm.mj.mj_forward(sm.m,d)
 assert d.ncon==0 and d.ne==d.nefc==1 and not sm.mj.mj_isSparse(sm.m) and sm.m.opt.disableflags==sm.m.opt.enableflags==0 and np.all(sm.m.dof_simplenum==0)
 J=d.efc_J.reshape(8);assert np.array_equal(J,[0]*6+[1]*2)
 dd=pt(d.efc_D[0]);H=np.empty((8,8));sm.mj.mj_fullM(sm.m,H,d.qM);M=H.copy()
 # One 0/1 Jacobian row: sqrMatTD returns D exactly at (6:8,6:8); addMDense adds M once there.
 H[6:,6:]+=dd[0];L=H.copy();rank=sm.mj.mju_cholFactor(L,1e-15);assert rank==8
 j=[pt(t) for t in J];free=[pt(t) for t in d.qfrc_smooth];ww=around(w,np.full(8,rad))
 inV=quad(P,[sub(x,pt(b)) for x,b in zip([pt(t) for t in np.r_[q,v]]+ww,xc)],D)
 cw,cs=branch(d,M,ww)
 out=dict(row=row,warm_center=list(w),halfwidth=rad,fixed_q=list(q),fixed_v=list(v),inV_upper=inV[1],warm_cost_upper=cw[1],smooth_cost_lower=cs[0],line_search_alpha=None,cost_decrease_lower=None,derivative_upper=None,gtol_lower=None,end_gradient_upper=None,scaled_gradient=None,next_V_upper=None,selector=None,status='UNKNOWN',failure=None,point_check_count=0,out_intervals=None)
 def reject(reason):out['failure']=reason;return out
 if inV[1]>=1/1024:return reject('input enclosure exceeds candidate')
 if cw[1]>cs[0]:return reject('initial selector')
 out['selector']='warm'
 ma=mat(M,ww);jr=sub(dot(j,ww),pt(d.efc_aref[0]))
 def grad(a,jr):
  force=negbox(mul(dd,jr))
  return [sub(sub(mi,fi),mul(ji,force)) for mi,fi,ji in zip(a,free,j)]
 g=grad(ma,jr);s=chsol(L,g);sn=norm(s)
 if sn[0]<1.01e-15:return reject('possible tiny search')
 mv=mat(M,s);jv=dot(j,s)
 q1=add(sub(dot(s,ma),dot(free,s)),mul(jv,mul(dd,jr)))
 q2=add(mul(pt(.5),dot(s,mv)),mul(pt(.5),mul(mul(jv,dd),jv)))
 if q1[1]>=0 or q2[0]<=0:return reject('quadratic curvature or descent unresolved')
 alph=div(negbox(q1),mul(pt(2),q2));out['line_search_alpha']=list(alph)
 # CGsearch recomputes identical rounded q1 and q2 at 0 and at alpha. The initial Newton
 # quotient and repeated derivative obey |fl(fl(2 alpha q2)+q1)| <= 32u*max|q1| for normal
 # positive denominators. This uses the repeated coefficients, not independent intervals.
 eps=np.finfo('d').eps
 decrease=negbox(add(mul(mul(alph,alph),q2),mul(alph,q1)))[0]
 # p0.cost and p1.cost reuse the identical quadratic constant, including its approximation.
 # cw bounds the initial objective. For CGeval constant recomputation with altered addition
 # order use 1 + its bound; slack > rounding of all terms in these boxes.
 err=up(128*eps*(1+abs(cw[0])+abs(cw[1])+mag(alph)**2*mag(q2)+mag(alph)*mag(q1)))
 out['cost_decrease_lower']=dn(decrease-err)
 if out['cost_decrease_lower']<=0:return reject('comparator p0 versus p1')
 dprime=up(32*eps*mag(q1)+1e-299);scale=1./(float(sm.m.stat.meaninertia)*8)
 gtol=dn(sm.m.opt.tolerance*sm.m.opt.ls_tolerance*sn[0]/scale*(1-32*eps));out['gtol_lower']=gtol;out['derivative_upper']=dprime
 if dprime>=gtol:return reject('initial line-search convergence')
 newa=[add(a,mul(alph,si)) for a,si in zip(ww,s)]
 mani=[add(a,mul(alph,b)) for a,b in zip(ma,mv)];jrn=add(jr,mul(alph,jv))
 gn=norm(grad(mani,jrn));out['end_gradient_upper']=gn[1];out['scaled_gradient']=up(scale*gn[1]*(1+32*eps))
 if out['scaled_gradient']>=sm.m.opt.tolerance:return reject('terminal Newton gradient; other exits unbounded')
 constraint=negbox(mul(dd,jrn));rhs=[add(fi,mul(ji,constraint)) for fi,ji in zip(free,j)]
 # Static derivatives are identical across the box (diagonal affine actuator damping).
 sm.derivative(sm.m._address,d._address,0);der=np.ascontiguousarray(d.qDeriv[d.mapD2M])
 mh=[fb.madd(fb.pt(float(a)),fb.pt(-sm.h),fb.pt(float(b))) for a,b in zip(d.qM,der)]
 acc,_=fb.factor_solve(mh,rhs,list(map(int,sm.m.dof_Madr)),list(map(int,sm.m.dof_parentid)))
 vp=[fb.madd(fb.pt(float(x)),fb.pt(sm.h),a) for x,a in zip(v,acc)];qp=[fb.madd(fb.pt(float(x)),fb.pt(sm.h),a) for x,a in zip(q,vp)]
 yi=qp+vp+newa;vv=quad(P,[sub(a,pt(b)) for a,b in zip(yi,xc)],D);out['next_V_upper']=vv[1];out['out_intervals']=yi
 if vv[1]>=1/1024:return reject('whole-fiber image enclosure')
 for val in [w,np.array([a[0] for a in ww]),np.array([a[1] for a in ww])]:
  y,gr=sm.evaluate(q,v,val,ref[row],0.,details='graph')
  assert gr[-1]==1 and all(a<=t<=b for t,(a,b) in zip(y,yi)),(y,yi)
 out.update(status='PASS_NATIVE_ONE_STEP_INCLUSION_ON_WARM_BOX',point_check_count=3)
 return out
allr=[]
for row in (0,76,170):
 xc=cent.copy();xc[0]=ref[row,0]
 for variant in [0,1]:
  q=xc[:8].copy();v=np.zeros(8)
  if variant:q[1]+=1e-7;v[2]=1e-8
  w=np.array([.02,-.04,.025,-.015,.01,-.005,.0003,-.0002])
  for rad in (2**-28,2**-32,2**-36,2**-40,2**-44,2**-48):
   allr.append(calc(row,q,v,w,rad,xc))
   if allr[-1]['status'].startswith('PASS'):break
all_pass=[r for r in allr if r['status'].startswith('PASS')]
put('nonlinear_invariance/native_newton_warm_boxes.json',dict(source=sha(Path(__file__)),native_binary=sm.inputs['runtime_libmujoco.so.3.2.3']['sha256'],rows=allr,pass_count=len(all_pass),fixed_q_v_slices=6,static_forward_calls=len(allr)+sm.coef_calls,integrations=0,full_q_v_proof=False))
print('boxes',len(allr),'certified',len(all_pass),[(r['row'],r['halfwidth'],r['failure']) for r in allr])
