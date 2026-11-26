"""Quintic rest-to-rest local round trip, parameterized by a proven tracking/stopping envelope.
The geometric proportions are a design choice. The physical amplitude is derived, never guessed.
"""
from pathlib import Path
import csv,hashlib,io,json,math
import numpy as np

# J1 rotates around the fixed gravity axis. Four turns of variation per unit amplitude.
WAYPOINT_DIRECTIONS=np.zeros((4,8))
WAYPOINT_DIRECTIONS[:,0]=[0.,1.,-1.,0.]
AXES=['q1_rad','q2_rad','q3_rad','q4_rad','q5_rad','q6_rad','left_m','right_m']
DT=.002
def interpolate(q,amp,vel,acc,jerk,hold_ticks):
    if hold_ticks<1:raise ValueError('positive hold budget required')
    way=q+WAYPOINT_DIRECTIONS*amp
    path=[q.copy() for _ in range(hold_ticks+1)]
    nlegs=[]
    for a,b in zip(way,way[1:]):
        delta=np.abs(b[:6]-a[:6])
        # Exact derivative suprema of 10u^3-15u^4+6u^5 on [0,1].
        time=max(np.max(1.875*delta/vel),np.max(np.sqrt((10/math.sqrt(3))*delta/acc)),np.max(np.cbrt(60*delta/jerk)))
        n=max(1,math.ceil(time/DT));nlegs.append(n)
        for i in range(1,n+1):
            u=i/n;s=u**3*(10+u*(-15+6*u))
            path.append(a+(b-a)*s if i<n else b.copy())
    path.extend([q.copy() for _ in range(hold_ticks)])
    return np.asarray(path),nlegs
def save(path,ref):
    path=Path(path);np.savez_compressed(path/'bench_path.npz',t_s=np.arange(len(ref))*DT,ref=ref)
    with (path/'bench_path.csv').open('x',newline='') as f:
        w=csv.writer(f);w.writerow(['index','time_s']+AXES)
        for i,r in enumerate(ref):w.writerow([i,i*DT]+list(r))
    return {n:hashlib.sha256((path/n).read_bytes()).hexdigest() for n in ('bench_path.csv','bench_path.npz')}
