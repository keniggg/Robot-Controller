"""Exact recurrence on the full autonomous mechanical state. Finite lists remain open unless a byte-identical successor is found."""
import sys
from pathlib import Path
sys.path.insert(0,str(Path(__file__).resolve().parent))
from common import *
sys.path.insert(0,str(C/'interval_transition'))
import static_map as sm
import numpy as np
dom=read(C/'geometry_binding/local_safe_domain.json')
lo=np.array(dom['lower']);hi=np.array(dom['upper'])
with np.load(C/'interval_transition/finite_states.npz') as f: refs=f['references']
with np.load(C/'interval_transition/inflight_extra.npz') as f: starts=f['destination']
with np.load(C/'stop_reachable_sets/prefix0_exact_vertices.npz') as f:
    k=next(k for k in f if f[k].shape==(4097,24));prior0=f[k]
results=[]
for j in (0,123,246):
    prior=prior0 if j==0 else starts[j:j+1]
    seen={a.tobytes():i for i,a in enumerate(prior)}
    n0=len(prior)-1
    x=prior[-1];oldq=x[:8].copy();cycle=None;h=hashlib.sha256()
    xmax=np.zeros(24);span=np.zeros(8);room=float('inf')
    for k in range(1,8193):
        y=sm.evaluate(x[:8],x[8:16],x[16:],refs[j],0.)
        assert np.all(y[:8]>=lo) and np.all(y[:8]<=hi)
        h.update(y.tobytes())
        xmax=np.maximum(xmax,np.abs(y));span=np.maximum(span,np.abs(y[:8]-oldq))
        room=min(room,float(min(np.min((y[:8]-lo)/(hi-lo)),np.min((hi-y[:8])/(hi-lo)))))
        if y.tobytes() in seen:
            cycle=dict(start=seen[y.tobytes()],end=k+n0,state_sha256=sm.vhash(y));break
        seen[y.tobytes()]=k+n0
        x=y
    results.append(dict(reference_row=j,archived_initial_prefix=n0,extra_math_edges=k,cycle=cycle,final_state=y.tolist(),
        initial_state_sha256=sm.vhash(prior[0]),sequence_sha256=h.hexdigest(),largest_displacement_from_start=span.tolist(),
        minimum_room_normalized=room,all_qv_warm_compared=True,finite_set_closed=cycle is not None))
dump(N/'cycle_search.json',dict(mode='fixed reference, eq active; no dependence on timestamps in autonomous model',advance='detached exact graph',rows=results,
     math_edges=sm.coef_calls,integrations=0,physical_trials=0))
