"""A discrete Lyapunov candidate, verified for the stored numerical Jacobian only."""
import sys
from fractions import Fraction
from pathlib import Path
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'soft_constraint_energy'))
from shared import *

def main():
    import mpmath as mp
    import numpy as np
    eq,path=design();rot=read(ROOT/'geometry_binding/local_safe_domain.json')
    x=np.asarray(eq['q8'])
    width=np.minimum(x-np.asarray(rot['lower']),np.asarray(rot['upper'])-x)
    h=.002
    scale=np.r_[width,width/h,width/(h*h)]
    fixed=ROOT/'discrete_stability/jacobians.npz'
    with np.load(fixed) as f:A=f['A24']
    As=A*scale[None,:]/scale[:,None]
    P=np.eye(24);power=As.copy()
    for _ in range(16):
        P += power.T @ P @ power
        power = power @ power
        if np.linalg.norm(power,2)<1e-14:break
    P=.5*(P+P.T)
    assert np.max(abs(np.linalg.eigvals(As)))<1
    iv=mp.iv
    iv.dps=65
    def exact(x):
        y=Fraction(x)
        return iv.mpf(y.numerator)/iv.mpf(y.denominator)
    def upper(z):return float(np.nextafter(float(z.b),np.inf))
    def lower(z):return float(np.nextafter(float(z.a),-np.inf))
    # Verify the complete input-binary64 linear operator weight, not only 24 spectra.
    # As is the exact real similarity transform of the stored numerical matrix.
    Si=list(map(exact,scale))
    Aiv=iv.matrix([[exact(A[i,j])*Si[j]/Si[i] for j in range(24)] for i in range(24)])
    Piv=iv.matrix([[exact(P[i,j]) for j in range(24)] for i in range(24)])
    Q=Piv-Aiv.T*Piv*Aiv
    qlower=min(lower(Q[i,i]-sum(abs(Q[i,j]) for j in range(24) if i!=j)) for i in range(24))
    pmax=max(upper(sum(abs(Piv[i,j]) for j in range(24))) for i in range(24))
    pmin=float(np.linalg.eigvalsh(P).min()/2)
    # Outward positive-pivot test for P-pmin*I, including off-diagonal terms.
    L=[[exact(int(i==j)) for j in range(24)] for i in range(24)]
    piv=[]
    for k in range(24):
        cur=Piv[k,k]-exact(pmin)-sum(L[k][j]**2*piv[j] for j in range(k))
        assert lower(cur)>0
        piv.append(cur)
        for i in range(k+1,24):
            L[i][k]=(Piv[i,k]-sum(L[i][j]*piv[j]*L[k][j] for j in range(k)))/cur
    assert qlower>0 and pmax>pmin>0
    contraction=upper(iv.sqrt(1-exact(qlower)/exact(pmax)))
    with np.load(path) as f:
        ref=f['ref']
    radius=lower(iv.sqrt(exact(pmin))*exact(float(np.max(abs(ref[:,0]-ref[0,0]))))/exact(width[0]))
    defect=lower((1-exact(contraction))*exact(radius))
    bound=upper(exact(radius)/iv.sqrt(exact(pmin)))
    assert 0<radius and contraction<1 and bound<1
    np.savez_compressed(ROOT/'terminal_invariant/ellipsoid_parameters.npz',P=P,state_scale=scale,frozen_jacobian=A)
    out=dict(state='q8,v8,warmstart8; reference constant, eq_active and latch fixed, time excluded',state_scale=scale.tolist(),
        design_source='normalized radius tied to the existing nominal J1 range, purely a candidate set',
        jacobian_sha256=sha(fixed),equilibrium_identities=ids(eq),method='65-digit directed interval products, LDL positive pivots of P-pmin I, Gershgorin for Q and Pmax, any vector not just samples',
        P_min_eigen_lower=pmin,P_max_eigen_upper=pmax,Q_min_eigen_lower=qlower,
        directed_LDL_min_pivot=min(lower(v) for v in piv),weighted_one_step_contraction_upper=contraction,ellipsoid_radius=radius,
        required_nonlinear_plus_binary_plus_center_offset_max_Pnorm=defect,
        actual_nonlinear_remainder_supremum=None,geometry_normalized_nearest_face_margin=1.,normalized_state_coordinate_abs_upper=bound,
        eight_velocity_abs_bounds_SI=[upper(exact(v)*exact(bound)) for v in scale[8:16]],
        authored_physical_settle_velocity_limits=None,full_native_invariance='UNPROVEN',
        interpretation='For z=D^-1(x-xc), the stored linear map sends every point of z^T P z <= R^2 strictly inside. The true non-linear native image remains to be included. A sufficient sup residual is (1-gamma)R in the same P norm, including nonzero rounded centre drift, all finite solver branches and reference-dependent centre. This radius has no physical quiet policy attached.',
        linearized_yaw_scope='Jacobian obtained about candidate row0; the physical real-arithmetic yaw symmetry of all equilibria does not prove binary64 P-norm bounds for every distinct reference.',
        new_integrations=0,new_native_forwards=0)
    save('terminal_invariant/ellipsoid_certificate.json',out)
    print('ELLIPSOID',pmin,pmax,qlower,contraction,radius,defect)
if __name__=='__main__':main()
