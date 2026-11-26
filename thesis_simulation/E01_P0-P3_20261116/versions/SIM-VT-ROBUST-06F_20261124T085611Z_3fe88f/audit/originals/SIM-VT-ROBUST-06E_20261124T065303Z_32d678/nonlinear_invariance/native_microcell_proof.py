"""Full discrete-map enclosure over 16 two-point binary64 axes crossed with 8 warm intervals."""
from pathlib import Path
import sys,math
R=Path(__file__).resolve().parents[1];sys.path.insert(0,str(R/'audit'));from io06e import *
source=src('C','interval_transition/static_map.py');sys.path.insert(0,str(source.parent));import static_map as sm
sys.path.insert(0,str(Path(__file__).resolve().parent));from boxes import *
tail=src('B','interval_transition/first_boundary.py');sys.path.insert(0,str(tail.parent));import first_boundary as fb
O=R/'nonlinear_invariance';meta=get(O/'native_microcell_enumeration.json')
assert meta['samples']==65536 and meta['packed_coefficients']==sha(O/'native_microcell_coefficients.npz')
raw=np.load(O/'native_microcell_coefficients.npz');shape=np.load(R/'terminal_candidates/shapes.npz');P=shape['A_P'];D=shape['D'];xc=shape['center'].copy()
ref=raw['fixed_reference'];xc[0]=ref[0]
ww=around(raw['anchor'],np.full(8,float(raw['warm_radius'])));qv=[tuple(a) for a in raw['endpoints']]
ss=[pt(v) for v in [0.]*6+[1.,1.]]
def named(name):
 l=raw[name+'_lo'];h=raw[name+'_hi'];return [tuple(map(float,v)) for v in zip(l,h)]
def matrix(name):
 v=named(name);return [v[i*8:i*8+8] for i in range(8)]
def neg(a):return -a[1],-a[0]
def mat(M,x):return [dot(row,x) for row in M]
def nrm(x):
 l=sum((min(abs(a),abs(b)) if a*b>0 else 0.)**2 for a,b in x);h=sum(mag(a)**2 for a in x)
 return dn(math.sqrt(l)*(1-2e-14)),up(math.sqrt(h)*(1+2e-14)+1e-300)
def rhs_solve(L,g):
 z=list(g)
 for i in range(8):
  if i:z[i]=sub(z[i],dot(L[i][:i],z[:i]))
  z[i]=div(z[i],L[i][i])
 for i in reversed(range(8)):
  for j in range(i+1,8):z[i]=sub(z[i],mul(L[j][i],z[j]))
  z[i]=div(z[i],L[i][i])
 return [neg(t) for t in z]
def calc():
 M=matrix('dense_M');L=matrix('L');free=named('f');a=named('a');dd=named('D')[0];ar=named('aref')[0];b=named('b')[0]
 ma=mat(M,ww);jr=sub(dot(ss,ww),ar);halfD=mul(pt(.5),dd)
 cw=mul(mul(halfD,jr),jr)
 for i in range(8):cw=add(cw,mul(mul(pt(.5),sub(ma[i],free[i])),sub(ww[i],a[i])))
 cs=mul(mul(halfD,b),b)
 srcV=quad(P,[sub(t,pt(c)) for t,c in zip(qv+ww,xc)],D)
 out=dict(input_cost=srcV,warm_cost=cw,smooth_cost=cs,gradient_upper=None,next_V_upper=None,first_unresolved_comparison=None,full_image_contained=False)
 def blocked(why):
  out['first_unresolved_comparison']=why;return out
 if srcV[1]>=1/1024:return blocked('microcell is not proven inside source')
 if cw[1]>cs[0]:return blocked('warm selector')
 def gradient(ma,jr):
  force=neg(mul(dd,jr))
  return [sub(sub(mi,fi),mul(j,force)) for mi,fi,j in zip(ma,free,ss)]
 g=gradient(ma,jr);s=rhs_solve(L,g);sn=nrm(s)
 if sn[0]<1.01e-15:return blocked('search norm')
 mv=mat(M,s);jv=dot(ss,s);q1=add(sub(dot(s,ma),dot(free,s)),mul(jv,mul(dd,jr)));q2=add(mul(pt(.5),dot(s,mv)),mul(pt(.5),mul(mul(jv,dd),jv)))
 if q1[1]>=0 or q2[0]<=0:return blocked('curvature/descent')
 alph=div(neg(q1),mul(pt(2),q2));out['alpha']=alph
 eps=np.finfo('d').eps
 dec=neg(add(mul(mul(alph,alph),q2),mul(alph,q1)))[0];err=up(128*eps*(1+abs(cw[0])+abs(cw[1])+mag(alph)**2*mag(q2)+mag(alph)*mag(q1)))
 out['decrease_lower']=dn(dec-err)
 if out['decrease_lower']<=0:return blocked('p0 versus p1 cost')
 dprime=up(32*eps*mag(q1)+1e-299);scale=1./(float(sm.m.stat.meaninertia)*8);gtol=dn(sm.m.opt.tolerance*sm.m.opt.ls_tolerance*sn[0]/scale*(1-32*eps))
 out.update(abs_derivative_upper=dprime,gtol_lower=gtol)
 if dprime>=gtol:return blocked('slope vs line-search tolerance')
 newa=[add(a,mul(alph,si)) for a,si in zip(ww,s)];mani=[add(a,mul(alph,b)) for a,b in zip(ma,mv)];jrn=add(jr,mul(alph,jv))
 gn=nrm(gradient(mani,jrn));out['gradient_upper']=up(scale*gn[1]*(1+32*eps))
 if out['gradient_upper']>=sm.m.opt.tolerance:return blocked('terminal scaled gradient')
 constraint=neg(mul(dd,jrn));rhs=[add(fi,mul(ji,constraint)) for fi,ji in zip(free,ss)]
 mh=[fb.madd(mi,fb.pt(-sm.h),di) for mi,di in zip(named('qM'),named('der'))]
 acc,_=fb.factor_solve(mh,rhs,list(map(int,sm.m.dof_Madr)),list(map(int,sm.m.dof_parentid)))
 vp=[fb.madd(v,fb.pt(sm.h),a) for v,a in zip(qv[8:],acc)];qp=[fb.madd(q,fb.pt(sm.h),v) for q,v in zip(qv[:8],vp)]
 image=qp+vp+newa;out['out_intervals']=image;val=quad(P,[sub(x,pt(y)) for x,y in zip(image,xc)],D);out['next_V_upper']=val[1]
 if val[1]>=1/1024:return blocked('successor terminal norm')
 for indices in [[0]*16,[1]*16,[0,1]*8]:
  qv0=np.array([a[i] for a,i in zip(qv,indices)])
  for wa in [raw['anchor'],np.array([b[0] for b in ww]),np.array([b[1] for b in ww])]:
   y,gr=sm.evaluate(qv0[:8],qv0[8:],wa,ref,0.,details='graph');assert gr[-1]==1 and all(l<=t<=h for t,(l,h) in zip(y,image))
 out['full_image_contained']=True;return out
res=calc();en=meta;code=sha(Path(__file__));out=dict(status='PASS_NATIVE_ONE_EDGE_24D_MICROCELL' if res['full_image_contained'] else 'UNKNOWN_NATIVE_MICROCELL',quantifiers='all 65,536 exact q/v encodings and all representable input values throughout each of eight nonzero-width warmstart intervals',halfwidth_warm=raw['warm_radius'].item(),qv_values_per_axis=2,all_24_axes_have_positive_width=True,
 applies_to_whole_terminal_ellipsoid=False,microcell_maps_into_self_proven=False,statement='F_h(microcell) lies within A_R/32; does not require F_h(microcell) lies within microcell',scope_assumptions='native qM, forward smooth force and acceleration, constraint D,aref,b and velocity damping are formed upstream of warmstart; linear constraint/Jacobian fixed; dense Hessian built from same qM and D, independent of starting qacc; only the finite warm comparator and Newton solve consume uncertain warm.',numeric=res,
 enum_code=sha(O/'native_microcell_enumerate.py'),proof_code=code,parent_newton_code=sha(O/'newton_local.py'),boxes_code=sha(O/'boxes.py'),sparse_tail=sha(tail),coefficient_receipt=sha(O/'native_microcell_enumeration.json'),shell_model=meta['source_model'],native_binary=meta['native_abi'],new_native_static_forward_calls=en['native_static_forward_calls']+sm.coef_calls,physical_steps=0,controller_dispatches=0)
put('nonlinear_invariance/native_microcell_certificate.json',out)
print(out['status'],res['next_V_upper'],res['first_unresolved_comparison'])
