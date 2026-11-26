"""Exact binary64 no-change velocity endpoints and a bounded static falsification search.

No native integration; the 4,096 archived mathematical images are never extended into
a new rollout. A single additional detached evaluation at their last state tests closure.
"""
import csv, itertools, json, math, sys
from fractions import Fraction as F
from pathlib import Path
here=Path(__file__).resolve().parent
sys.path.insert(0,str(here.parent/'interval_transition'))
import static_map as sm
import numpy as np

def same_q(q,v):return sm.plus_prod(q,sm.h,v)==q
def endpoint(q,sign):
    """Last velocity in the monotone half-line of binary64 speeds preserving this q."""
    f=F(float(q));nextpos=np.nextafter(q,math.inf*sign)
    trial=float((F(float(nextpos))-f)/(2*F(sm.h)))
    while not same_q(q,trial):trial=np.nextafter(trial,0.)
    while same_q(q,np.nextafter(trial,math.inf*sign)):trial=np.nextafter(trial,math.inf*sign)
    fail=np.nextafter(trial,math.inf*sign)
    assert same_q(q,trial) and not same_q(q,fail)
    return float(trial),float(fail)
def main():
    archive=here.parent/'stop_reachable_sets/prefix0_exact_vertices.npz'
    frozen=sm.read(here.parent/'stop_reachable_sets/prefix0_orbit.json')
    with np.load(archive,allow_pickle=False) as obj: states=obj['states'];ref=obj['ref']
    assert sm.sha(archive)==frozen['vertices_sha256'] and len(states)==4097
    q=states[0,:8].copy();vobs=states[:,8:16];wobs=states[:,16:]
    assert np.all(states[:,:8].view('u8')==q.view('u8'))
    vl=np.zeros(8);vh=np.zeros(8);rows=[]
    for i,qi in enumerate(q):
        vl[i],first_down=endpoint(qi,-1);vh[i],first_up=endpoint(qi,1)
        assert np.min(vobs[:,i])>=vl[i] and np.max(vobs[:,i])<=vh[i]
        rows.append(dict(axis=sm.m.joint(i).name,q0_hex=qi.hex(),
          max_negative_velocity_still_same_q=float(vl[i]),max_positive_velocity_still_same_q=float(vh[i]),
          negative_bound_hex=vl[i].hex(),positive_bound_hex=vh[i].hex(),
          adjacent_negative_outside_hex=first_down.hex(),adjacent_positive_outside_hex=first_up.hex(),
          largest_observed_abs_velocity=float(max(abs(vobs[:,i]))),
          max_used_fraction_of_halfcell=float(max(np.max(vobs[:,i])/vh[i],np.min(vobs[:,i])/vl[i]))))
    sm.csvout(here/'quantized_velocity_limits.csv',rows)
    # Robust fallback: exact solution of one last detached 2 ms graph image.
    end=states[-1]
    y=sm.evaluate(q,end[8:16],end[16:],ref,0.)
    enumerated={x.tobytes() for x in states}
    if y.tobytes() in enumerated:raise RuntimeError('a cycle was found; verify and characterize separately')
    # Exact separating hyperplane test on the 16 correlated coordinates using original
    # binary64 source values as exact dyadics. Floating search only selects directions.
    points=states[:,8:].copy();dest=y[8:]
    pow2=np.frexp(np.max(abs(points),axis=0))[1]
    mat=np.ldexp(points,-pow2);pt=np.ldexp(dest,-pow2)
    scaled_basis=np.eye(16)
    directions=list(scaled_basis)
    # Analytic direction and data-derived SVD directions include thin cross-variable directions.
    _,_,basis=np.linalg.svd(mat-mat.mean(axis=0),full_matrices=False)
    directions.extend(basis); directions.extend(basis[::-1])
    closest=np.argmin(np.sum((mat-pt)**2,axis=1))
    directions.extend([pt-mat[closest],pt-mat.mean(axis=0)])
    for _ in range(100):
        cn=mat[closest].copy() if _==0 else cn
        diff=pt-cn;directions.append(diff.copy())
        vertex=mat[np.argmax(mat@diff)]
        d=vertex-cn;f=np.dot(diff,d)/max(np.dot(d,d),1e-100);cn+=np.clip(f,0,1)*d
    witness=None
    for normal in directions:
        for v in (normal,-np.asarray(normal)):
            v=np.ldexp(v,-pow2)
            if pt.size and dest@v>max(points@v)+1e-13:
                n=[F(float(x)) for x in v]
                d=sum(F(float(x))*a for x,a in zip(dest,n))
                b=max(sum(F(float(x))*a for x,a in zip(row,n)) for row in points)
                if d>b:
                    witness=dict(normal=[float(x).hex() for x in v],exact_separation_numerator=(d-b).numerator,exact_separation_denominator=(d-b).denominator)
                    break
        if witness:break
    # Independent-domain candidate: fixed q, velocity satisfying the exact quantization cells,
    # warmstart zero or a stored correlated warmstart. A single actual failure suffices.
    failed=None;tested=0
    # First test velocity excitation from the widest individual cell; stop after first falsifier.
    vlist=[]
    for j in np.argsort(-vh):
        for vector in (vl,vh):
            v=np.zeros(8);v[j]=vector[j];vlist.append(v)
    vlist.extend(np.where(np.array(s),vh,vl) for s in itertools.product([False,True],repeat=8))
    for v in vlist:
        if failed:break
        for w in [np.zeros(8),end[16:]]:
            nxt=sm.evaluate(q,v,w,ref,0.);tested+=1
            if np.any(nxt[:8]!=q):
                # Do not use subtraction on a signed offset as a proof of distinct doubles.
                j=np.flatnonzero(nxt[:8].view('u8')!=q.view('u8'))
                failed=dict(v_input=v.tolist(),warmstart_input=w.tolist(),next_velocity=nxt[8:16].tolist(),
                    next_q=nxt[:8].tolist(),changed_axis_indices0=j.tolist(),
                    q_change_ulps=[int(abs(int(q[i].view('u8'))-int(nxt[i].view('u8')))) for i in j],
                    speeds_input_stay_in_quantization_cell=all(same_q(q[i],v[i]) for i in range(8)))
                break
    out=dict(model_sha256=frozen['model_sha256'],path_sha256=frozen['path_sha256'],new_initial_state_sha256=frozen['source_state_sha256'],
       native_arithmetic='IEEE RN ties-even, separate binary64 product and add. Continuous real threshold alone would miss the endpoint ulps.',
       prefix=0,reference_row=0,position=q.tolist(),source_sha256=sm.sha(archive),
       one_extra_archived_endpoint_query=True,archived_last_state_sha256=sm.vhash(end),archived_last_successor_sha256=sm.vhash(y),
       last_successor=y.tolist(),last_successor_in_4097_enumerated_states=False,
       convex_hull_separating_witness=witness,convex_hull_proved_invariant=False,
       fixed_quantization_cell_falsifier=failed,analytic_cell='For each of 8 coordinates, all binary64 successor velocities between the two inclusive limits preserve the stored q exactly; adjacent outside value provably changes it.',
       measured_4096_edges_use_worst_fraction=max(r['max_used_fraction_of_halfcell'] for r in rows),
       additional_independent_static_inputs=tested,additional_terminal_image_at_last_vertex=1,
       steps_granted=0,physical_steps=0,external_dispatch=0,
       residual_gap='Need uniform bound on velocity and finite Newton warmstart successors in a correlated set contained strictly inside the rounding cell; or a replayed exact cycle. A finite retained-q orbit does not supply this bound.')
    sm.write(here/'quantized_certificate.json',out)
    print(tested,'counterexample axes',None if failed is None else failed['changed_axis_indices0'],'hull',witness is not None)
if __name__=='__main__':main()
