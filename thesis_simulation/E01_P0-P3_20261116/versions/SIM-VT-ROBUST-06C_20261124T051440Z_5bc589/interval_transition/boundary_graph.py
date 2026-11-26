"""Unroll the first three clauses of the finite reference graph. No live world is advanced."""
import sys
from pathlib import Path
sys.path.insert(0,str(Path(__file__).resolve().parent))
import static_map as sm
from static_map import np,O,ROOT,B,A,read,write,sha,bits,li
def inputs(name):
    if name=='old':
        state=sm.seed
        path=A/'bench_trajectory/bench_path.npz'
        identity=read(B/'initial_state_identity/readback/bound_bench_108.json')
    else:
        identity=read(ROOT/'equilibrium/bound_candidate.json')
        state=np.load(ROOT/'equilibrium/new_initial_108.npy',allow_pickle=False)
        path=ROOT/'equilibrium_search/bench_path.npz'
    expected=identity.get('state_vector_sha256',identity.get('state_sha256'))
    assert sm.vhash(state)==expected and sha(path)==identity['path_sha256']
    with np.load(path,allow_pickle=False) as ar:r=ar['ref'].copy()
    assert bits(r[0])==bits(r[1])==bits(state[25:33])
    return identity,state,r,path
def main(name):
    identity,state,r,path=inputs(name)
    x0=np.r_[state[1:9],state[9:17],state[17:25]]
    nodes=[]
    for step,x,rows in [(0,x0,[0]),(1,None,[0,1]),(2,None,[0,1]),(2,None,[2])]:
        if step:x=np.array(nodes[step-1]['q1']+nodes[step-1]['v1']+nodes[step-1]['warmstart1'])
        assert all(bits(r[k])==bits(r[rows[0]]) for k in rows)
        xn,c=sm.evaluate(x[:8],x[8:16],x[16:],r[rows[0]],step*sm.h,True)
        c.update(source_sim_step=step,reference_rows=rows,branch='common' if step<2 else 'frozen_0_or_1' if rows[0]==0 else 'row_2')
        nodes.append(c)
    if name=='old':
        base=read(B/'interval_transition/first_boundary.json')['state_first_boundary']
        assert np.array_equal(base['q'],nodes[0]['q1_enclosure']) and np.array_equal(base['v'],nodes[0]['v1_enclosure'])
    for n in nodes:
        assert n['forward_delta_time']==n['native_step_calls']==0
    write(O/(name+'_edges.json'),dict(scheme=name,model_sha256=sha(sm.xml),runtime_sha256=sm.inputs['runtime_libmujoco.so.3.2.3']['sha256'],
        model_scene_sha256=identity['scene_sha256'],source_state_sha256=sm.vhash(state),path_sha256=sha(path),steps=nodes,
        covered_common_seconds=[0,0.004],covered_branched_seconds=[.004,.006],qv_type='binary64 mathematical graph image',native_steps=0,
        signed_rounding='first enclose all arithmetic in the packed solver, then restrict to the unique frozen-library solve result for the bit-exact singleton, then verify using RN-even separate binary64 multiply and add. No initial interval perturbation assumed.'))
    print(name,'static encodings',len(nodes),'physical steps',0)
if __name__=='__main__':
    main(sys.argv[1])
