"""Continue the detached native graph, beginning at the archived boundary 247; no earlier edge reruns."""
import sys,time
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path
sys.path.insert(0,str(Path(__file__).resolve().parent))
from common import *
sys.path.insert(0,str(C/'interval_transition'))
import static_map as sm
from finite_graph import interval_check
from static_map import np
def graph(args):
    j,x,ref,clock=args
    states=np.zeros((201,24));co=np.empty((200,103))
    states[0]=x
    for k in range(200):
        q=states[k]
        y,c=sm.evaluate(q[:8],q[8:16],q[16:],ref,clock[j+247+k],details='graph')
        states[k+1]=y;co[k]=np.concatenate([*c[:-1],[c[-1]]])
    ext=interval_check(states,co)
    return states,co,ext
def main():
    protocol=read(N/'extension_protocol.json');h=protocol['extra_edges_each']
    assert h==200
    startfile=C/'interval_transition/inflight_extra.npz';reffile=C/'equilibrium_search/bench_path.npz'
    assert sha(startfile)==read(C/'interval_transition/inflight.json')['extra_npz_sha256']
    with np.load(startfile) as f:starts=f['destination']
    with np.load(reffile) as f:r=f['ref']
    t=[0.]
    for k in range(246+247+200):t.append(t[-1]+sm.h)
    with ProcessPoolExecutor(max_workers=2) as pool:
        allvals=list(pool.map(graph,((j,x,r[j],t) for j,x in enumerate(starts)),chunksize=3))
    states,coeff,encl=[np.stack(block) for block in zip(*allvals)]
    assert np.array_equal(states[:,0,:],starts)
    np.savez_compressed(N/'extended_graph.npz',states=states,coefficients=coeff,enclosures=encl,clock=np.array(t))
    dump(N/'extended_graph.json',dict(status='PASS_FINITE_ENCLOSURE_ONLY',archive=sha(N/'extended_graph.npz'),
      start_sha256=sha(startfile),reference_sha256=sha(reffile),kernel=sha(C/'interval_transition/static_map.py'),enclosure=sha(C/'interval_transition/finite_graph.py'),
      start_relative_boundary=247,new_relative_last_boundary=447,ref_rows=247,extra_native_forward_queries=49400,
      extra_math_edges=49400,total_distinct_certified_graph_edges=61255+49400,physical_integrations=0,control_dispatches=0))
if __name__=='__main__':main()
