"""Finite graph proof search in an exact binary64 mechanical state quotient, one frozen reference.

No native integrator is called. Each graph vertex is a new static input. A cycle
is accepted only after replay of every member with unchanged ctrl/eq/other slots.
"""
from pathlib import Path
import sys
HERE=Path(__file__).resolve().parent
sys.path.insert(0,str(HERE.parent/"interval_transition"))
import static_map as sm
import numpy as np

root=HERE.parent
candidate=sm.read(root/"equilibrium/bound_candidate.json")
seed=np.load(root/"equilibrium/new_initial_108.npy",allow_pickle=False)
assert seed.shape==(108,) and sm.vhash(seed)==candidate["state_vector_sha256"]
ref=seed[25:33].copy()
assert sm.bits(sm.seed[33:])==sm.bits(seed[33:]) and sm.m.nsensor==0 and sm.m.nplugin==0
initial=seed[1:25].copy()
assert not np.any(initial[8:])
state=initial.copy()
states=[]; visited={};match=None
config=sm.read(HERE/"exact_orbit_protocol.json")
limit=config["max_edges"]
t=0.0
box=sm.read(root/"geometry_binding/local_safe_domain.json")
lo=np.array(box["lower"]);hi=np.array(box["upper"])
for i in range(limit+1):
    assert np.all(lo<=state[:8]) and np.all(state[:8]<=hi)
    tag=sm.bits(state)
    if tag in visited:
        match=(visited[tag],i)
        break
    visited[tag]=i;states.append(state.copy())
    if i==limit: break
    state=sm.evaluate(state[:8],state[8:16],state[16:],ref,t)
    t+=sm.h
chain=np.stack(states)
np.savez_compressed(HERE/"prefix0_exact_vertices.npz",states=chain,closing_or_last=state,ref=ref)
proof=[]
if match is not None:
    start,stop=match
    for i in range(start,stop):
        s=chain[i]
        dest=chain[start if i==stop-1 else i+1]
        times=[]
        for alt_t in (0.,float(i)*sm.h,2048.):
            out=sm.evaluate(s[:8],s[8:16],s[16:],ref,alt_t)
            assert sm.bits(out)==sm.bits(dest)
            times.append(alt_t)
        proof.append(dict(source_vertex=i,target_vertex=start if i==stop-1 else i+1,
            from_sha256=sm.vhash(s),to_sha256=sm.vhash(dest),metamorphic_times_s=times))
angmax=np.max(np.abs(chain[:,8:14]),axis=0);linmax=np.max(np.abs(chain[:,14:16]),axis=0)
receipt=dict(prefix_index=0,reference_index=0,mechanical_components=["q8","v8","warmstart8"],
    other_components="eq enabled; same reference8, applied forces, actuation flags and other integration slots; sim time is a label in this autonomous model",
    forward_source_file_sha256=sm.sha(sm.src/"engine_forward.c"),map_implementation_sha256=sm.sha(root/"interval_transition/static_map.py"),
    model_sha256=candidate["model_sha256"],path_sha256=candidate["path_sha256"],source_state_sha256=candidate["state_vector_sha256"],
    mathematical_edges_checked=match[1] if match else limit,distinct_vertices=len(chain),max_budget_edges=limit,
    repeated_mechanical_state=match is not None,cycle_start=match[0] if match else None,cycle_period=match[1]-match[0] if match else None,
    identical_successors_rechecked=proof,max_abs_angular_speed_rad_s=angmax.tolist(),max_abs_slider_speed_m_s=linmax.tolist(),
    max_abs_q_change=(np.max(np.abs(chain[:,:8]-initial[:8]),axis=0)).tolist(),
    finite_vertex_set_with_exact_images_closed=match is not None,
    open_neighborhood_invariant_proved=False,all_stop_branches_included=False,
    software_physical_policy_bound=False,source_control_latch="fixed sequence, no control/scheduling callbacks",
    actual_integrations=0,dispatches=0,isolated_static_queries=sm.coef_calls,vertices_sha256=sm.sha(HERE/"prefix0_exact_vertices.npz"))
sm.write(HERE/"prefix0_orbit.json",receipt)
print("Prefix 0",receipt["mathematical_edges_checked"],"edges,",len(chain),"distinct; repeated:",match)
