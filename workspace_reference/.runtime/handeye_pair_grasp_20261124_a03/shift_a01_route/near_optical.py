"""Seek a camera-nearer station with J3/J5 fixed; offline only."""
import json,itertools
import numpy as np
from scipy.optimize import minimize
from scipy.spatial.transform import Rotation
import one_axis as r
import analyze as a
from centered import go

def rel(q):
    t=np.linalg.inv(a.fk(a.qb)@a.X)@a.fk(q)@a.X
    return 1000*np.linalg.norm(t[:3,3]),np.degrees(np.arccos(np.clip((np.trace(t[:3,:3])-1)/2,-1,1)))

J=np.array([0,1,3,5])
def state(v):
    q=a.qb.copy();q[J]=a.qb[J]+v;return q
def objective(v):
    dist,ang=rel(state(v));return (dist/18.)**2+(ang/9.)**2+.08*v@v
b=[(max(r.lo[i]-a.qb[i],-.53),min(r.hi[i]-a.qb[i],.53)) for i in J]
def fit(e):
    # Center geometry smooth constraints. Physical boxes are checked on the
    # resulting counterfactual route using the source independent enclosure.
    def con(v):
        C=a.batch_fk(np.array([state(v)]))[0]@a.X;P=(r.world-C[:3,3])@C[:3,:3]
        f=r.co.copy();f[:4,2]-=e-r.threshold
        return np.r_[((P@f.T)[:,:4]/20.).ravel(),(P[:,2]-.135)*10.]
    opts=[minimize(objective,v,method='SLSQP',bounds=b,constraints=[dict(type='ineq',fun=con)],options=dict(ftol=1e-8,maxiter=70)) for v in (np.zeros(4),np.full(4,.1))]
    good=[f for f in opts if con(f.x).min()>-1e-5]
    return state(min(good,key=lambda f:f.fun).x) if good else None

s=json.loads((a.here/'closest_robust_candidate.json').read_bytes())
q0=np.radians(s['terminal']['q_deg'])
bestscore=objective((q0-a.qb)[J]); best=None
for edge in (58.,52.,47.,43.,65.,72.):
    g=fit(edge)
    if g is None:continue
    for w in (.02,.3,1.1):
        q,steps,fail=go(q0,g,1,w)
        for i,step in enumerate(steps):
            new=np.radians(step['q_deg']);score=objective((new-a.qb)[J])
            if score<bestscore-1e-4:
                bestscore=score;best=dict(goal_edge=edge,steps=s['steps']+steps[:i+1],residual=rel(new),q_deg=step['q_deg'],max_joint_change_deg=np.max(abs(np.degrees(new-a.qb))),delta_from_qb_deg=np.degrees(new-a.qb).tolist(),failed_tail=fail,centering_weight=w)
    print(edge,'goal',np.round(rel(g),2),'best',best['residual'] if best else rel(q0),flush=True)
if best:
    bs=np.array([row['lower_px_mm_mm'] for row in best['steps']]);best['lower_px_mm_mm']=bs.min(axis=0).tolist();a.save('camera_nearest.json',best)
