import numpy as np, json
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
def quad(P,delta,D):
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
