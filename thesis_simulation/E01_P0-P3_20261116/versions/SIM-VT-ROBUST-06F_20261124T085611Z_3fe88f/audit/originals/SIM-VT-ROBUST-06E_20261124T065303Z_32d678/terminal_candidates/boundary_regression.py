"""Seven deterministic guard/geometry challenges. All computations are static arithmetic or archived actual outputs."""
from base import *
import numpy as np
from fractions import Fraction as F
from mathematics_stub import exact_v
def main():
 f=np.load(T/'shapes.npz');strips=readrows(T/'unresolved_8_strips.csv');cases=[]
 def put(i,name,ok,detail):
  assert ok,(i,detail);cases.append(dict(id=i,case=name,observed='PASS',actual=detail,scope='offline deterministic; zero physical edges'))
 # Adjacent outer-enclosures intentionally overlap by last-place binary rounding; no gaps.
 es=[(F(float(x['lower_m'])),F(float(x['upper_m']))) for x in strips]
 edges=[(a+b)/2 for a,b in es]+[q for ab in es for q in ab]
 belongs=lambda z:[j for j,(a,b) in enumerate(es) if a<=z<=b]
 put(1,'8 common-mode strip edges',all(belongs(z) for z in edges) and all(y[0]<=x[1] for x,y in zip(es,es[1:])) and len([s for s in strips if s['original_after_geometric_screen']=='EMPTY'])==2,'24 endpoint/midpoint inputs plus 7 contiguous-boundary comparisons. Two original strips are rigorously empty.')
 P=f['A_P'];u=np.eye(24);d=f['D']
 def inner_outer(v):
  direction=np.linalg.solve(P,v);direction/=np.sqrt(direction@P@direction);return [(a,exact_v(a*direction,P)) for a in [-1.000001,-.999999,.999999,1.000001]]
 for idx,name,v in [(2,'signed finger common',d[6]*u[6]+d[7]*u[7]),(3,'signed finger differential',-d[6]*u[6]+d[7]*u[7]),(4,'warmstart boundary',d[22]*u[22]+d[23]*u[23])]:
  results=inner_outer(v)
  put(idx,name,all((val<=1)==(abs(a)<1) for a,val in results),json.dumps([(a,float(t)) for a,t in results]))
 put(5,'outside all old strips',not belongs(es[0][0]-F(1,10**16)) and not belongs(es[-1][1]+F(1,10**16)),'two exact rational out-of-domain inputs rejected')
 ex=readrows(T/'terminal_counterexamples.csv');counter=next(x for x in ex if x['claim'].startswith('unconditional X1'))
 put(6,'layer switch before eligible',F(float(counter['evidence']))>F(float(f['phase_level'][50]))**2,'native example '+counter['pair']+' passes X1 but single edge does not reach X2')
 # For two D caps: t = normalized common displacement. At |t|=1/20 both cap inequalities hold.
 caps=lambda t:(t<=F(1,20),t>=F(-1,20))
 scal=[F(-1,2),F(-1,20),F(0),F(1,20),F(1,2)]
 states=[caps(t) for t in scal];put(7,'two cap overlap and recovery dispatch',states==[(True,False),(True,True),(True,True),(True,True),(False,True)] and all(any(s) for s in states),'L / LR / LR / LR / R; boundary equality retained exactly via rational signs')
 table(T/'fault_tests_1_7.csv',cases)
if __name__=='__main__':main()
