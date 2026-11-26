"""Finite-difference local linearizations of the fixed-binary map on static scratch points."""
import sys
from pathlib import Path
D=Path(__file__).resolve().parent;sys.path.insert(0,str(D.parent/'interval_transition'))
import static_map as sm
from static_map import np,ROOT,read,write,csvout,bits,li
from boundary_graph import inputs
identity,s,refs,path=inputs('new')
assert read(ROOT/'geometry_binding/geometry_proof.json')['status']=='PASS'
x=np.r_[s[1:9],s[9:17],s[17:25]]
r=refs[0].copy()
def f(y,u):
    return sm.evaluate(y[:8],y[8:16],y[16:],u,0.,False)
image,c=sm.evaluate(x[:8],x[8:16],x[16:],r,0.,True)
M=np.empty((8,8)); sm.mj.mj_fullM(sm.m,M,np.array(c['M_packed']))
# Use physical units independently for hinge and sliding coordinates.
def increments(a,b):
    return np.array([a]*6+[b]*2)
dx=np.r_[increments(1e-6,1e-8),increments(1e-5,1e-6),increments(1e-4,1e-6)]
dr=increments(1e-6,1e-8)
rows=[]
results={}; spectra=[]
for scale in (.25,1.,4.):
    mat=np.zeros((24,24)); refmat=np.zeros((24,8))
    for j in range(24):
        d=np.eye(24)[j]*dx[j]*scale
        mat[:,j]=(f(x+d,r)-f(x-d,r))/(2*d[j])
    for j in range(8):
        d=np.eye(8)[j]*dr[j]*scale
        refmat[:,j]=(f(x,r+d)-f(x,r-d))/(2*d[j])
    eig=np.linalg.eigvals(mat)
    vals=np.array(sorted(eig,key=lambda z: (-abs(z),z.real,z.imag)))
    spectra.append(dict(multiplier=scale,spectral_radius=float(abs(vals[0])),max_singular_value=float(np.linalg.norm(mat,2)),
            warmstart_input_column_norm=float(np.linalg.norm(mat[:,16:24],np.inf)),
            perturb_qv_blocks=dx.tolist(),absolute_change_to_baseline=None))
    for j,z in enumerate(vals):rows.append(dict(scale=scale,rank=j+1,real=z.real,imag=z.imag,modulus=abs(z)))
    results[scale]=(mat,refmat)
a,g=results[1.]
for row,(mat,_) in zip(spectra,results.values()):row['absolute_change_to_baseline']=float(np.max(abs(a-mat)))
np.savez_compressed(D/'jacobians.npz',A24=a,A16=a[:16,:16],B24=g,A24_quarter=results[.25][0],A24_x4=results[4.][0],
                    indicative_full32=np.block([[a,g],[np.zeros((8,24)),np.eye(8)]]),M=M)
csvout(D/'local_spectrum.csv',rows)
write(D/'stability.json',dict(status='PARTIAL_LOCAL_DERIVATIVE_DIAGNOSTIC',input=identity['state_vector_sha256'],
    reference_q8=r.tolist(),path_sha256=sm.sha(path),model=sm.sha(sm.xml),A24_order=['q8','v8','warmstart8'],constant_eq_active=1,
    nominal_map_residual_q8=li(image[:8]-x[:8]),nominal_map_residual_v8=li(image[8:16]-x[8:16]),
    nominal_map_residual_warmstart8=li(image[16:]-x[16:]),bitwise_fixed_point=bits(image)==bits(x),one_step_force_N_Nm=li(np.array(c['qfrc_smooth'])+np.array(c['qfrc_constraint'])),
    native_solver_iterations=c['solver_niter'],constraint_force=c['lambda_native'],constraint_R=c['eq_impedance_R'],
    mass_extremes=li(np.linalg.eigvalsh(M)[[0,-1]]),mass_implicit_extremes=c['mass_implicit_eigenvalue_range'],
    kp=li(sm.m.actuator_gainprm[:,0]),kv=li(-sm.m.actuator_biasprm[:,2]),timestep_s=sm.h,environment=dict(calls=sm.coef_calls,physical_steps=0,integrator_calls=0),
    finite_difference=spectra,augmented_ctrl_exact_unit_eigenvalues=8,reference_update='r_next=r on each frozen reference fiber, eq_active fixed discrete bit',
    caveat='Finite differences evaluate the native discrete response locally for this fixed process and tested scales. Floating-point branch boundaries and an entire terminal set are not covered; stored matrices are smooth-scale diagnostics rather than rigorous nonlinear contraction rates.'))
print('Jacobian spectral ranges',[(r['multiplier'],r['spectral_radius'],r['warmstart_input_column_norm']) for r in spectra])
