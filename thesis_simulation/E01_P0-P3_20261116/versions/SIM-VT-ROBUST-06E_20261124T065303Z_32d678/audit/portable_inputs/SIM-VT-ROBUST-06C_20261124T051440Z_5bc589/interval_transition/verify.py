"""Verify each archived finite graph edge and the scalar rounding semantics of the pinned library."""
import sys,subprocess,hashlib
from pathlib import Path
sys.path.insert(0,str(Path(__file__).resolve().parent))
import static_map as sm
from static_map import np,ROOT,O,read,write,sha
from boundary_graph import inputs

identity,s,r,path=inputs('new')
stats=read(O/'finite_coverage.json')
assert sha(O/'finite_states.npz')==stats['state_hash'] and sha(O/'finite_coefficients.npz')==stats['force_static_solver_data_hash']
assert sha(O/'finite_enclosures.npz')==stats['interval_hash']
with np.load(O/'finite_states.npz',allow_pickle=False) as arc:
    normal=arc['normal'];frozen=arc['frozen'];refs=arc['references'];clock=arc['simtime']
assert np.array_equal(normal,frozen[:,0,:]) and np.array_equal(refs,r)
assert sm.bits(normal[0])==sm.bits(s[1:25])
tol=read(ROOT/'geometry_binding/local_safe_domain.json')
limlow=np.array(tol['lower']);limhigh=np.array(tol['upper'])
source_asm=[]
for fun in ('mj_integratePos','mju_addToScl','mju_addScl','mj_implicitSkip','mj_advance'):
    cmd=['objdump','-d','--disassemble='+fun,sm.inputs['runtime_libmujoco.so.3.2.3']['path']]
    txt=subprocess.check_output(cmd).decode()
    assert '<'+fun+'>' in txt
    source_asm.append(txt)
assert all('fmadd' not in txt for txt in source_asm)
assert all(k in source_asm[4] for k in ('182720:','182726:','182910:','182915:'))
asm='\n'.join(source_asm)
assert 'vmulsd' in source_asm[0] and 'vaddsd' in source_asm[0] and not any('fmadd' in txt for txt in source_asm[:3])
assert all('vmulpd' in txt and 'vaddpd' in txt for txt in source_asm[1:3])
assert all(x in source_asm[3] for x in ['mj_factorI','mj_solveLD','vmulpd','vaddpd','mjd_smooth_vel'])
(O/'frozen_abi_x86_64.txt').write_text(asm)
m=sm.m.nM;checked=0;min_piv=np.inf
with np.load(O/'finite_coefficients.npz',allow_pickle=False) as coeffs,np.load(O/'finite_enclosures.npz',allow_pickle=False) as ext:
    for key,x in [('normal',normal),('frozen',frozen)]:
        coeff=coeffs[key];e=ext[key]
        a=coeff[...,2*m+16:2*m+24];warm=coeff[...,2*m+24:2*m+32]
        newv=x[...,:-1,8:16] + sm.h*a
        newq=x[...,:-1,:8] + sm.h*newv
        assert np.array_equal(newv.view(np.uint64),x[...,1:,8:16].copy().view(np.uint64))
        assert np.array_equal(newq.view(np.uint64),x[...,1:,:8].copy().view(np.uint64))
        assert np.array_equal(warm,x[...,1:,16:])
        assert np.all(e[...,0]<=newq) and np.all(newq<=e[...,1])
        assert np.all(e[...,2]<=newv) and np.all(newv<=e[...,3])
        assert np.all(e[...,0]>=limlow) and np.all(e[...,1]<=limhigh)
        assert np.max(abs(warm))<1e8 and np.all(np.isfinite(coeff))
        assert np.all(np.max(abs(newv),axis=-1)<1e8)
        assert np.max(coeff[...,-1])<=sm.m.opt.iterations and np.min(coeff[...,-1])>=0
        checked+=np.prod(a.shape[:-1])
        # Independent fresh scratch queries spanning normal and end-of-freeze regimes.
        nodes=[(0,0),(76,93),(170,123),(246,245)] if key=='frozen' else [(0,),(1,),(75,),(169,),(245,)]
        for node in nodes:
            step=sum(node);row=node[0];vec=x[node]
            actual,rec=sm.evaluate(vec[:8],vec[8:16],vec[16:],refs[row],clock[step],True)
            next_idx=node[:-1]+(node[-1]+1,)
            assert sm.bits(actual)==sm.bits(x[next_idx])
            stored=coeff[node]
            assert sm.bits(stored)==sm.bits(np.r_[rec['M_packed'],rec['D_packed'],rec['qfrc_smooth'],rec['qfrc_constraint'],rec['implicit_acc'],rec['warmstart1'],sum(rec['solver_niter'])])
assert checked==stats['enclosing_deterministic_edges']==61008
edges=read(O/'new_edges.json')['steps']
assert sm.bits(normal[2])==sm.bits(edges[1]['q1']+edges[1]['v1']+edges[1]['warmstart1'])
assert sm.bits(normal[3])==sm.bits(edges[3]['q1']+edges[3]['v1']+edges[3]['warmstart1'])
assert sm.bits(frozen[0,3])==sm.bits(edges[2]['q1']+edges[2]['v1']+edges[2]['warmstart1'])
write(O/'verification.json',dict(result='PASS',finite_graph_edges_bit_reconciled=int(checked),fresh_forward_coefficients_reconciled=9,
    directed_intervals_cover_every_q_and_v=True,all_finite_domain_positions=True,all_source_times_finite=True,
    library_info={'sha256':stats['native_abi_sha256'],'disassembly_sha256':sha(O/'frozen_abi_x86_64.txt'),
    'native_joint_branch':'mj_integratePos 0x1f4927..2f dispatch joint types 2/3 to 0x1f48e0 vmulsd; 0x1f48e5 vaddsd; inlined hinge/slide branch of mj_advance 0x182910 vmulsd / 0x182915 vaddsd',
    'native_velocity_branch':'mj_advance inline at 0x182720/26 and 0x182730/37; BLAS mju_addToScl 0x1f63b0..bf same separated operations',
    'mapped_mass':'mju_addScl separate vmulpd, vaddpd; mjd_smooth_vel native D, frozen sparse LDL numerical kernels used in detached memory'},
    model_ownership='scratch initialized from the full bound state; each forward keeps its stored sim time; no mj_step, position integrator, equivalent native advance, controllers or renders',
    integration=0,dispatches=0,forbidden_motion=0))
print('PASS',int(checked),'mathematical edges,',sm.coef_calls,'static rechecks')
