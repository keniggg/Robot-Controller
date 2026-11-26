"""Directed enclosures for the original binary64 equality and servo subgraphs on each correlated cell."""
from fractions import Fraction as F
import sys,math,numpy as np,hashlib,json
from pathlib import Path
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'audit'))
from io06e import *
U=F(1,2**53);tiny=F(1,2**1074)
def up(x):
 y=float(x)
 return float(np.nextafter(y,np.inf)) if F(y)<x else y
def down(x):return -up(-x)
def rt(x):
 a=math.sqrt(up(x))
 while F(a)*F(a)<x:a=float(np.nextafter(a,np.inf))
 return F(a)
def pt(a):return F(a),F(a)
def mag(b):return max(abs(t) for t in b)
def fp(l,h):
 eps=U*max(abs(l),abs(h))+tiny;return l-eps,h+eps
def add(a,b):return fp(a[0]+b[0],a[1]+b[1])
def sub(a,b):return add(a,(-b[1],-b[0]))
def mul(a,b):
 c=[x*y for x in a for y in b];return fp(min(c),max(c))
def div(a,b):
 assert b[0]>0
 c=[x/y for x in a for y in b];return fp(min(c),max(c))
def pack(z):return [down(z[0]),up(z[1])]
def digest(a):return hashlib.sha256(json.dumps(a,separators=(',',':'),sort_keys=True,allow_nan=False).encode()).hexdigest()
def setdata(name):
 file=out/('model_'+name+'.dat')
 vals=np.loadtxt(file);tail=2*24*24+24+2
 g=vals[-tail-24*24:-tail].reshape(24,24)
 def row(ids,w):
  v=[sum(F(float(g[j,i]))*s for j,s in zip(ids,w)) for i in range(24)]
  return v[0],rt(sum(t*t for t in v[1:]))
 return {s:row(indices,coeff) for s,indices,coeff in [(str(i),[i],[1]) for i in range(16)]+[('ev',[14,15],[1,1]),('diff',[7,6],[F(1,2),F(-1,2)]),('ew',[22,23],[1,1])]}
out=R/'interval_branch_bound';rows0=rows(out/'cells.csv');compiled=get(R/'nonlinear_invariance/compiled.json')
eq=get(src('D','admission/equality_submap_certificate.json'))
assert get(R/'terminal_candidates/solver_channel_budget.json')['A_inside_parent']
data={n:setdata(n) for n in ['A','D']}
i0,i1,width,mid,power=map(F,compiled['eq_solimp'][0]);diag=compiled['diag'];q0=compiled['center'];ref=compiled['reference']
res=[]
for raw in rows0:
 key=raw['candidate'];factor=F(1,int(key.split('_')[1])) if '_' in key else F(1)
 rec=dict(id=raw['id'],parent=raw['parent'],strip=raw['strip'],candidate=key,input_set_hash=raw['input_set_hash'],native_output_submap_sha=None,terminal_leaf=raw['terminal_leaf'],servo_effort_outward=None,all_servos_unsaturated=None,physical_equality_sum=None,common_velocity_interval=None,differential_position_interval=None,common_warm_interval=None,native_impedance=None,native_regularizer=None,native_aref=None,real_containment_margin=raw['containment_margin'] or None,native_containment_margin=None,native_Fh_W_norm_remainder_upper=None,whole_native_solver_state='unknown',proof_status=raw['status'])
 if raw['status']!='EMPTY_PROVED':
  l,h=map(lambda s:F(float(s)),(raw['normalized_left'],raw['normalized_right']))
  absmin=min(abs(l),abs(h)) if l*h>0 else 0
  cap=rt(max(F(0),1-absmin**2))
  def project(k,ctr=0):
   g,n=data[key[0]][k];ends=[g*l,g*h]
   return (F(ctr)+factor*(min(ends)-n*cap),F(ctr)+factor*(max(ends)+n*cap))
  e=(max(F(float(raw['lo'])),F(eq['signed_position_residual_m'][0])),min(F(float(raw['hi'])),F(eq['signed_position_residual_m'][1])))
  # Also intersect signed physical support using exact the serialized first generator.
  path='interval_branch_bound/model_'+key[0]+'.dat'
  meta=next(x for x in metas if x['candidate']==key[0]) if 'metas' in globals() else None
  if meta is None:
   metas=get(out/'generators.json');meta=next(x for x in metas if x['candidate']==key[0])
  em0=F(q0[6])+F(q0[7]);a=F(meta['common_generator_coefficient_m'])
  # The printed common coefficient may have one addition rounding; include a symmetric allowance.
  eps=F(2,2**52)*abs(a)+tiny
  ev=[em0+factor*(a*x+y) for x in (l,h) for y in (-eps,eps)]
  e=(max(e[0],min(ev)),min(e[1],max(ev)));assert e[0]<=e[1]
  vel=fp(*project('ev'));w=project('ew');dd=project('diff',(F(q0[7])-F(q0[6]))/2)
  # mu=abs(e)/width < midpoint; this contact-free model has just the bilateral equality.
  abse=(min(abs(e[0]),abs(e[1])) if e[0]*e[1]>0 else F(0),mag(e))
  x=div(abse,pt(width));assert x[1]<mid
  I=add(pt(i0),mul(pt(i1-i0),mul(pt(2),mul(x,x))))
  reg=div(mul(sub(pt(1),I),pt(diag)),I)
  a0=sub(mul(pt(-eq['stored_B_s']),vel),mul(mul(pt(eq['stored_K_s2']),I),e))
  servo=[];inside=True
  for j in range(8):
   kp=compiled['gains'][j];kd=compiled['damps'][j];cmd=ref[j]
   # J1 reference translates the fiber center by the same yaw increment. Expand for affine
   # native bias/gear roundoff across every allowed row; prismatic refs are unchanged.
   q=project(str(j),q0[j]);v=project(str(j+8))
   y=add(mul(pt(kp),sub(pt(cmd),q)),mul(pt(-kd),v))
   err=(F(128)*U)*(F(kp)*(abs(F(cmd))+mag(q)+2)+F(kd)*mag(v)+1)+tiny
   y=(y[0]-err,y[1]+err);lohi=compiled['effort'][j]
   inside=inside and float(y[0])>lohi[0] and float(y[1])<lohi[1]
   servo.append(pack(y))
  rec.update(servo_effort_outward=json.dumps(servo),all_servos_unsaturated=inside,physical_equality_sum=pack(e),common_velocity_interval=pack(vel),differential_position_interval=pack(dd),common_warm_interval=pack(w),native_impedance=pack(I),native_regularizer=pack(reg),native_aref=pack(a0),whole_native_solver_state='cost and line-search branches, coefficient rounding and final LDL not fully enclosed')
 else:rec['whole_native_solver_state']='vacuous: empty input'
 rec['native_output_submap_sha']=digest({k:v for k,v in rec.items() if k!='native_output_submap_sha'})
 res.append(rec)
tab('interval_branch_bound/native_cell_bounds.csv',res)
print(len(res),'nodes; feasible servo clamps excluded for all=',all(r['all_servos_unsaturated'] for r in res if r['proof_status']!='EMPTY_PROVED'))
