"""Sample, then bound full nominal segments for measured board poses."""
import numpy as np
from scipy.optimize import minimize
import analyze as a

goal=np.array([20.,120.,20.]); opt_target=np.array([42.,135.,45.])
vals=lambda q: a.values(np.array([q]))[0]
def endpoint(ids):
    ids=np.array(ids)
    def get(delta):
        q=a.qb.copy();q[ids]+=delta;return q
    constraint=lambda d:(vals(get(d))-opt_target)/np.array([50.,60.,60.])
    bounds=[(max(a.fk.limits[i,0]-a.qb[i],-.6),min(a.fk.limits[i,1]-a.qb[i],.6)) for i in ids]
    good=[]
    for seed in [np.zeros(len(ids)),np.full(len(ids),.04),np.full(len(ids),-.04)]:
        s=minimize(lambda d:d@d,seed,method='SLSQP',constraints=[dict(type='ineq',fun=constraint)],bounds=bounds,options=dict(maxiter=120,ftol=1e-9))
        if s.success and constraint(s.x).min()>-1e-6:good.append(s)
    return get(min(good,key=lambda s:s.fun).x) if good else None

def leg(q,r):
    delta=r-q
    rows=a.values(q+np.linspace(0.,1.,101)[:,None]*delta)
    # Certify full line segment using midpoint enclosure at every 0.015 degree
    # of cumulative joint travel. Numerical subdivision never changes the route.
    N=max(1,int(np.ceil(np.sum(abs(np.degrees(delta)))/.015)))
    half=abs(delta)/(2*N)
    lower=np.array([np.inf]*3)
    for k in range(0,N,128):
        coords=(.5+np.arange(k,min(k+128,N)))/N
        lower=np.minimum(lower,a.values(q+coords[:,None]*delta,half).min(axis=0))
    return dict(sampled_101_min=rows.min(axis=0).tolist(),whole_segment_lower=lower.tolist(),intervals=N)
def route(points):
    legs=[leg(l,r) for l,r in zip(points,points[1:])]
    return dict(joints_deg=np.degrees(points).tolist(),legs=legs,continuous_min=np.min([l['whole_segment_lower'] for l in legs],axis=0).tolist())
def screen(points,min_pixels):
    for l,r in zip(points,points[1:]):
        v=a.values(l+np.linspace(0.,1.,35)[:,None]*(r-l)).min(axis=0)
        if np.min(v-[min_pixels,123.,23.])<0:return False
    return True

def improve_mid(start,end,mid,min_pixels):
    if screen([start,mid,end],min_pixels):return mid
    ts=np.linspace(0.,1.,15)[:,None]
    def cons(v):
        q=v[:6]
        rows=a.values(np.vstack([start+ts*(q-start),q+ts*(end-q)]))[1:-1]
        return ((rows-[v[6],123.,23.])/[1.,3.,3.]).ravel()
    seed=np.r_[mid,15.];bounds=[(max(a.fk.limits[j,0],mid[j]-.44),min(a.fk.limits[j,1],mid[j]+.44)) for j in range(6)]+[(-60.,min_pixels)]
    opt=minimize(lambda v:-v[6]+.1*np.dot(v[:6]-mid,v[:6]-mid),seed,bounds=bounds,constraints=[dict(type='ineq',fun=cons)],method='SLSQP',options=dict(maxiter=55,ftol=1e-7))
    return opt.x[:6]
data={}
for name,end in [('exact',a.qb),('J1J4J6_local',endpoint([0,3,5])),('all_except_J3_J5',endpoint([0,1,3,5]))]:
    if end is None: data[name]=None; continue
    mid=improve_mid(a.qa,end,a.mid_old,30 if name!='exact' else 21)
    points=[a.q0,a.qa,mid,end]
    data[name]=dict(endpoint=a.describe(end),endpoint_delta_deg=np.degrees(end-a.qb).tolist(),q0_qa_mid_endpoint=route(points))
    print(name,data[name]['endpoint_delta_deg'],data[name]['q0_qa_mid_endpoint']['continuous_min'],flush=True)
    a.save('routes.json',data)
