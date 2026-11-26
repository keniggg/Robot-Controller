from pathlib import Path
import itertools
import json
import numpy as np
import one_axis as r
import analyze as a
from centered import go
s=json.loads((a.here/'centered_candidate.json').read_bytes())
pos=np.radians(s['end_q_deg']); all_steps=s['steps'][:]; history=[]
for level in [85.,76.,68.,60.,57.,52.,48.,43.]:
    goal=r.endpoint(level)
    if goal is None:continue
    candidates=[]
    for weight in [.02,.3,1.3,3.]:
        v,steps,fail=go(pos,goal,1,weight)
        candidates.append((max(abs(np.degrees(v-a.qb))),v,steps,fail))
    score,p,steps,fail=min(candidates,key=lambda z:z[0])
    if score<max(abs(np.degrees(pos-a.qb)))-1e-7:
        pos=p;all_steps+=steps
    history.append(dict(level=level,closest_max_deg=max(abs(np.degrees(pos-a.qb))),fail=fail,added=len(steps),pos=np.degrees(pos).tolist()))
all_bounds=np.array([s['lower_px_mm_mm'] for s in all_steps])
report=dict(steps=all_steps,history=history,lower_px_mm_mm=all_bounds.min(axis=0).tolist(),terminal=a.describe(pos),delta_deg=np.degrees(pos-a.qb).tolist())
a.save('closest_robust_candidate.json',report)
print(json.dumps({k:v for k,v in report.items() if k not in ('steps','history')},indent=2),len(all_steps))
