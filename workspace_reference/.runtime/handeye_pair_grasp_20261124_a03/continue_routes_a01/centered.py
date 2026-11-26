"""Counterfactual one-axis moves around center-framed intermediate views."""
import numpy as np
from scipy.optimize import minimize
import one_axis as r
import analyze as a

def fit(q, prev, edge, delta=.6):
    ids=np.array([0,1,3,5])
    def state(x):
        p=q.copy();p[ids]+=x;return p
    def constraints(x):
        C=a.batch_fk(np.array([state(x)]))[0]@a.X
        P=(r.world-C[:3,3])@C[:3,:3]
        f=r.co.copy();f[:4,2]-=edge-r.threshold
        return np.r_[((P@f.T)[:,:4]/20.).ravel(),(P[:,2]-.154)*10.]
    bounds=[(max(r.lo[i]-q[i],-delta),min(r.hi[i]-q[i],delta)) for i in ids]
    def fun(x):
        return x@x+.2*np.sum((q[ids]+x-prev[ids])**2)
    result=minimize(fun,np.clip(prev[ids]-q[ids],np.array(bounds)[:,0],np.array(bounds)[:,1]),constraints=[dict(type='ineq',fun=constraints)],bounds=bounds,method='SLSQP',options=dict(maxiter=60,ftol=1e-9))
    if constraints(result.x).min()>=-1e-6:return state(result.x)

def go(q,target,stop_words,margin_weight):
    start=q.copy();words=r.lattice_goal(q,target);total=words*r.unit;rows=[];bad=[]
    for i in range(210):
        remain=np.rint((start+total-q)/r.unit).astype(int)
        if max(abs(remain))<=stop_words:return q,rows,None
        opts=[];bad=[]
        for j in np.flatnonzero(abs(remain)>1):
            n=min(22,abs(remain[j]))
            if abs(remain[j])-n==1:n-=1
            inc=int(n*np.sign(remain[j]));v=q.copy();v[j]+=inc*r.unit
            b=r.step_bounds(q,j,np.sign(inc))
            if b is None or np.min(b-[20.,120.,20.])<0:
                bad.append([int(j+1),b.tolist() if b is not None else None]);continue
            prog=np.clip(np.dot(v-start,total)/max(1e-15,total@total),0.,1.)
            offset=np.degrees(v-start-prog*total)
            opts.append((offset@offset-margin_weight*min(b[0],75.),j,inc,v,b))
        if not opts: return q,rows,dict(remaining_words=remain.tolist(),at_q_deg=np.degrees(q).tolist(),rejected=bad)
        _,j,n,q,b=min(opts,key=lambda k:k[0]);rows.append(dict(joint=int(j+1),delta=n,q_deg=np.degrees(q).tolist(),lower_px_mm_mm=b.tolist()))
    raise RuntimeError('step guard')

def run():
    tried=[]
    for target_edge in (68.,85.,99.):
        goal=r.endpoint(target_edge)
        if goal is None:continue
        for e in (85.,97.,75.):
            points=[a.qa]
            for t in np.linspace(.123,.9,7):
                q=a.qa+t*(goal-a.qa);p=fit(q,points[-1],e)
                if p is None:p=fit(q,points[-1],e-12.)
                if p is None:break
                points.append(p)
            if len(points)!=8:continue
            points.append(goal)
            for weight in (.02,.3):
                pos=a.q0.copy();rows=[];fail=None
                for s,pt in enumerate(points):
                    pos,b,fail=go(pos,pt,1 if s in (0,len(points)-1) else 13,weight)
                    rows.extend(b)
                    if fail:
                        fail=dict(segment=s,**fail);break
                out=dict(target_q_deg=np.degrees(goal).tolist(),end_q_deg=np.degrees(pos).tolist(),goal_delta_deg=np.degrees(goal-a.qb).tolist(),goal_minus_realized_deg=np.degrees(goal-pos).tolist(),intermediate_waypoints_deg=np.degrees(points).tolist(),bound_edge_px_depth_mm_clearance_mm=np.min([b['lower_px_mm_mm'] for b in rows],axis=0).tolist(),steps=rows,fail=fail,target_edge=target_edge,intermediate_edge=e,weight=weight)
                tried.append(dict(goal_edge=target_edge,edge=e,weight=weight,steps=len(rows),fail=fail))
                print('case',target_edge,e,weight,len(rows),fail['segment'] if fail else 'pass',flush=True)
                if not fail:
                    a.save('centered_candidate.json',out);a.save('centered_search.json',tried);return
        a.save('centered_search.json',tried)
if __name__=='__main__':run()
