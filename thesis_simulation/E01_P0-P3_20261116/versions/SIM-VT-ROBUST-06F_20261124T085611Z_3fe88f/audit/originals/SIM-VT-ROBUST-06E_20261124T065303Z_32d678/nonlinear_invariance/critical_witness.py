"""Binary64 warmstart decision on an 8-dimensional warm box at a frozen q,v,r slice."""
from pathlib import Path
import sys, math, json
R=Path(__file__).resolve().parents[1];sys.path.insert(0,str(R/'audit'))
from io06e import *
source=src('C','interval_transition/static_map.py')
sys.path.insert(0,str(source.parent));import static_map as sm
import numpy as np
# Each elementary, rounded binary64 operation is enclosed on both sides; matrix-vector
# accumulation order is covered separately by an absolute dot-product error allowance.
neg=-np.inf;pos=np.inf
def dn(x):return float(np.nextafter(float(x),neg))
def up(x):return float(np.nextafter(float(x),pos))
def pt(x):return (float(x),float(x))
def add(x,y):return dn(x[0]+y[0]),up(x[1]+y[1])
def sub(x,y):return add(x,(-y[1],-y[0]))
def mul(x,y):
 a=[i*j for i in x for j in y];return dn(min(a)),up(max(a))
def div(x,y):
 assert y[0]>0
 return mul(x,(dn(1/y[1]),up(1/y[0])))
def mag(x):return max(abs(x[0]),abs(x[1]))
def dot(a,b):
 v=pt(0);s=0.
 for x,y in zip(a,b):
  term=mul(x,y);s=up(s+mag(term));v=add(v,term)
 # Includes reassociation/FMA, and sparse off-diagonal products with their alternate order.
 err=up(128*np.finfo('d').eps*s+1e-300)
 return add(v,(-err,err))
def escale(d,x):return [div(a,pt(s)) for a,s in zip(x,d)]
def quad(P,delta):
 x=escale(D,delta);v=pt(0)
 for i in range(24):v=add(v,mul(x[i],dot([pt(f) for f in P[i]],x)))
 return v
def around(c,rad):return [(dn(float(x-y)),up(float(x+y))) for x,y in zip(c,rad)]
def branch(d,M,w):
 J=d.efc_J.reshape(1,8)[0];assert np.array_equal(J,[0]*6+[1,1])
 halfD=mul(pt(.5),pt(d.efc_D[0]))
 jar=sub(dot([pt(x) for x in J],w),pt(d.efc_aref[0]))
 cost=mul(mul(halfD,jar),jar)
 for i in range(8):
  mi=dot([pt(z) for z in M[i]],w)
  cost=add(cost,mul(mul(pt(.5),sub(mi,pt(d.qfrc_smooth[i]))),sub(w[i],pt(d.qacc_smooth[i]))))
 return cost,mul(mul(halfD,pt(d.efc_b[0])),pt(d.efc_b[0]))
def js(x):return json.dumps(x,separators=(',',':'),allow_nan=False)
def key(v):return sm.vhash(v)
f=np.load(R/'terminal_candidates/shapes.npz')
P=f['A_P'];D=f['D'];center0=f['center'];refs=f['refs']
horizons=[(1.,[-.64,0.,.92]),(1/32,[-.6,0.,.6])]
c=np.zeros(24);c[6:8]=D[6:8];a=np.linalg.solve(P,c);zmax=a/np.sqrt(c@a)
certs=[];witness=[];additional_forward=0
for radius,levels in horizons:
 for row in (0,61,160):
  ref=refs[row];xc=center0.copy();xc[0]+=ref[0]-refs[0,0]
  for level in levels:
   xv=xc+radius*level*D*zmax
   q=xv[:8];v=xv[8:16];wbase=xv[16:]
   u=sm.seed.copy();u[0]=0.;u[1:9]=q;u[9:17]=v;u[17:25]=wbase;u[25:33]=ref
   d=sm.mj.MjData(sm.m);sm.mj.mj_setState(sm.m,d,u,sm.spec)
   sm.mj.mj_forward(sm.m,d);additional_forward+=1
   assert d.ncon==0 and d.nefc==1 and d.time==0 and np.array_equal(d.ctrl,ref) and d.eq_active[0]
   M=np.empty((8,8));sm.mj.mj_fullM(sm.m,M,d.qM)
   for direction in [0,-1,1]:
    for magnitude in ([0.] if direction==0 else [.05,.12,.5,1.,2.]):
     w=wbase.copy();w[1]+=direction*magnitude
     box=around(w,np.array([1e-5]*6+[1e-8]*2)*radius)
     inp=quad(P,[sub(x,pt(y)) for x,y in zip([pt(i) for i in np.r_[q,v]]+box,xc)])
     if inp[1]>radius*radius:continue
     cw,cs=branch(d,M,box)
     sel='smooth' if cw[0]>cs[1] else 'warm' if cw[1]<=cs[0] else 'unresolved'
     y,gr=sm.evaluate(q,v,w,ref,0.,details='graph')
     val=quad(P,[sub(pt(x),pt(b)) for x,b in zip(y,xc)])
     rec=dict(radius=radius,reference_row=row,qL_plus_qR_m=sum(q[6:]),level=level,indices='q[0:8],v[0:8] fixed; 8 warm axes have positive width',source_q_v_ref_sha=key(np.r_[q,v,ref]),source_q_v_reference=js(np.r_[q,v,ref].tolist()),warm_bounds=js(box),state_cost_upper=inp[1],radius_squared=radius*radius,warm_cost_bounds=js(cw),smooth_cost_bounds=js(cs),selector=sel,center_next_cost_upper=val[1],center_next_hash=key(y),next_center_vector=js(y.tolist()),iterations=gr[-1],full_fiber_image=None,contains_entire_fiber_image=False)
     if sel=='smooth':
      # Native warmstart always replaces all 8 acceleration slots for this fiber.
      # The force workspace is last populated from efc_b before the solver initializes.
      # Check extremes and center against the unique output as an independent implementation check.
      corners=[np.array([b[i] for b in box]) for i in (0,1)]
      for z in corners:
       yp=sm.evaluate(q,v,z,ref,0.);assert sm.bits(y)==sm.bits(yp)
      rec['full_fiber_image']=key(y);rec['contains_entire_fiber_image']=val[1]<radius*radius
     certs.append(rec)
     if direction and sel=='smooth':break
by={}
for r in certs:by.setdefault((r['radius'],r['source_q_v_ref_sha']),[]).append(r)
for (rad,srcid),g in by.items():
 w=next((r for r in g if r['selector']=='warm'),None);s=next((r for r in g if r['selector']=='smooth'),None)
 if w and s:witness.append(dict(radius=rad,source_q_v_ref_sha=srcid,strict_warm=w['warm_cost_bounds'],strict_smooth=s['warm_cost_bounds'],comparison_cost=w['smooth_cost_bounds'],output_identical=w['center_next_hash']==s['center_next_hash'],claim_refuted='a single warmstart cost branch at this fixed q,v,reference'))
print('selector stats:',len(certs),[(r['radius'],r['selector'],r['warm_cost_bounds'],r['smooth_cost_bounds'],r['state_cost_upper'],r['center_next_cost_upper']) for r in certs if r['level']==0 and r['reference_row']==0],flush=True)
assert certs
tab('nonlinear_invariance/native_warm_fibers.csv',certs)
if witness:tab('nonlinear_invariance/native_selector_witness.csv',witness)
put('nonlinear_invariance/native_slice.json',dict(frozen_abi=sm.inputs['runtime_libmujoco.so.3.2.3']['sha256'],code=sha(Path(__file__)),source_files={n:sha(sm.src/n) for n in ['engine_forward.c','engine_core_constraint.c','engine_solver.c','engine_support.c']},fiber_rows=len(certs),positive_width_native_inclusions=sum(r['contains_entire_fiber_image'] for r in certs),quantified_full_dimensional_input=False,native_point_forwards=sm.coef_calls+additional_forward,covered_axes='all 8 warmstart coordinates only; 16 q/v coordinates singleton, frozen reference row',selector_counts={x:sum(r['selector']==x for r in certs) for x in ('smooth','warm','unresolved')},strict_selector_counterexamples=len(witness),native_steps=0))
