"""Target floating line-search boundary on frozen local physical fibers; no integrator."""
from pathlib import Path
import sys,math,itertools,time,resource
R=Path(__file__).resolve().parents[1];sys.path.insert(0,str(R/'audit'))
from io06e import *
srcfile=src('C','interval_transition/static_map.py');sys.path.insert(0,str(srcfile.parent));import static_map as sm
import numpy as np
# Finite deterministic hypotheses: native next acceleration, nextafter, powers of two along
# isolated arm/finger directions and the two finger modes. No candidate parameter changes.
f=np.load(R/'terminal_candidates/shapes.npz');P=f['A_P'];D=f['D'];c=f['center'];refs=f['refs']
dirs=list(np.eye(8));d=np.zeros(8);d[6:]=1.;dirs.append(d.copy());d[6:]=[1.,-1.];dirs.append(d.copy())
seen={};evidence=[];states=[];images=[];started=time.monotonic()
def qform(x,xc):
 assert np.all((x[:8]/xc[:8]>.5)&(x[:8]/xc[:8]<2))
 z=(x-xc)/D;v=z@P@z;ab=abs(z)@abs(P)@abs(z)
 return np.nextafter(v+1e-12*ab+1e-300,np.inf)
for row in [0,76,170]:
 xc=c.copy();xc[0]=refs[row,0]
 for mode in (0,1):
  q=xc[:8].copy();v=xc[8:16].copy()
  if mode:q[2]+=1e-7;v[4]=2e-8
  y0=sm.evaluate(q,v,np.zeros(8),refs[row],0.);w0=y0[16:]
  for i,dr in enumerate(dirs):
   for k,sg in itertools.product([0]+list(range(10,75,2)),[-1,1]):
    w=w0 if k==0 else w0+sg*dr*2.**-k;x=np.r_[q,v,w];xh=sm.vhash(x)
    if xh in seen:continue
    iv=qform(x,xc)
    y,gr=sm.evaluate(q,v,w,refs[row],0.,details='graph');ov=qform(y,xc)
    idx=len(evidence);seen[xh]=idx;states.append(x);images.append(y)
    evidence.append(dict(idx=idx,row=row,mode=mode,perturbation_axis=i,dyadic_negative_exponent=k,sign=sg,input_hash=xh,image_hash=sm.vhash(y),in_V_upper=iv,out_V_upper=ov,inside_input=iv<1/1024,inside_image=ov<1/1024,accepted_newton_iterations=gr[-1],max_warm_change=float(abs(y[16:]-w).max())))
    assert time.monotonic()-started<180
distributions={str(n):sum(r['inside_input'] and r['accepted_newton_iterations']==n for r in evidence) for n in set(r['accepted_newton_iterations'] for r in evidence)}
with (R/'nonlinear_invariance/near_stationary_witnesses.npz').open('xb') as fp:np.savez_compressed(fp,x=np.array(states),y=np.array(images))
tab('nonlinear_invariance/near_stationary_candidates.csv',evidence)
print('static inputs',len(evidence),'static forwards',sm.coef_calls,'inside input iteration distribution', {k:int(v) for k,v in distributions.items()},'wall seconds',time.monotonic()-started)
# The byte-level receipt is calculated from the saved arrays by assess_exit.py.
