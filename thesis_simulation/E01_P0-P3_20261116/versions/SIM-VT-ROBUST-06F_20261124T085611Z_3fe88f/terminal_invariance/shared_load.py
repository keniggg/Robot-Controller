"""Componentwise, signed propagation of the same load through Newton and implicitfast.

Operates on interval matrices, without a simulator. The native coefficient-domain
hypothesis is recorded separately and requires independent evidence.
"""
import sys
from fractions import Fraction
from pathlib import Path
import mpmath as mp
import numpy as np
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'audit'))
from common import *
iv=mp.iv
iv.dps=55
def exact(v):
    x=Fraction(float(v))
    return iv.mpf(x.numerator)/x.denominator
def ivp(a,b):
    return iv.mpf([exact(a).a,exact(b).b])
def outbounds(x):
    return [float(np.nextafter(float(x.a),-np.inf)),float(np.nextafter(float(x.b),np.inf))]
def u(x):
    return outbounds(x)[1]
def inverse(M):
    n=M.rows
    mid=np.array([[float(M[i,j].mid) for j in range(n)] for i in range(n)])
    Y=iv.matrix([[exact(v) for v in row] for row in np.linalg.inv(mid)])
    err=iv.eye(n)-Y*M
    norm=max(u(sum(abs(err[i,j]) for j in range(n))) for i in range(n))
    assert norm<1
    yn=max(u(sum(abs(Y[i,j]) for j in range(n))) for i in range(n))
    bound=u(exact(yn)/(1-exact(norm)))
    result=iv.matrix([[ivp(-bound,bound) for j in range(n)] for i in range(n)])
    for k in range(11):
        result=Y+err*result
    return result,norm
def main():
    sources={}
    def use(k,rel):
        p=source(k,rel);sources[str(p.relative_to(VERS))]=digest(p);return p
    data=rows(use('E','terminal_candidates/warm_model_coefficients.csv'))
    co={(v['quantity'],int(v['i']),int(v['j'])):ivp(float(v['lower']),float(v['upper'])) for v in data}
    rho=get(use('D','admission/equality_submap_certificate.json'))['native_rounding_error_upper']['regularizer']
    m=get(use('E','nonlinear_invariance/compiled.json'))
    parms=np.load(use('E','terminal_candidates/shapes.npz'))
    h=exact(m['timestep'])
    mass=iv.matrix([[co['M',i,j]+ivp(-1e-7,1e-7) for j in range(8)] for i in range(8)])
    J=iv.matrix([0]*6+[1,1]); D=1/(co['R',0,0]+ivp(-rho,rho))
    # Last binary64 division forming the stored reciprocal of the regularizer.
    D=D+ivp(-2e-17,2e-17)
    Hinv,rhoH=inverse(mass+J*D*J.T)
    # These are coefficient/solver perturbation gains on the exact-real shared
    # stored-coefficient systems. Rounding in storage of M+h*d, RHS or LDL is
    # an additional residual, not included as if it were a physical free force.
    Kinv,rhoK=inverse(mass+h*iv.diag([exact(k) for k in m['damps']]))
    normW=iv.matrix([[exact(a) for a in row] for row in parms['A_W']])
    normP=iv.matrix([[exact(a) for a in row] for row in parms['A_P']])
    scales=[exact(x) for x in parms['D']]
    iz=iv.zeros(8,1)
    def gains(name,gh,gk,direct,scalar):
        aw=Hinv*gh+direct
        acc=Kinv*(gk+J*(scalar-D*(J.T*aw)[0]))
        residual=iv.matrix([a/s for a,s in zip(list(h*h*acc)+list(h*acc)+list(aw),scales)])
        ans={}
        for k,form in [('Schur_W',normW),('terminal_P',normP)]:
            val=(residual.T*form*residual)[0]
            ans[k]=u(iv.sqrt(iv.mpf([0,val.b])))
        return dict(channel=name,**ans)
    table_rows=[]
    for i in range(8):
        axis=iv.eye(8)[:,i]
        for label,gh,gk,da in [('same_free',axis,axis,iz),('newton_rhs_only',axis,iz,iz),
                               ('implicit_rhs_only',iz,axis,iz),('newton_output_only',iz,iz,axis)]:
            table_rows.append(dict(axis=i+1,**gains(label,gh,gk,da,0)))
    table_rows.append(dict(axis=0,**gains('same_scalar_constraint_force',J,iz,iz,1)))
    table_rows.append(dict(axis=0,**gains('incremental_constraint_force_after_solver',iz,iz,iz,1)))
    table('terminal_invariance/component_gains.csv',table_rows)
    def dump(M):
        return [[outbounds(M[i,j]) for j in range(8)] for i in range(8)]
    put('terminal_invariance/signed_transfer.json',dict(Hinv=dump(Hinv),Kinv=dump(Kinv),
       inverse_residual_inf_upper=[rhoH,rhoK],controller='frozen 2ms soft equality and viscous damping',
       coordinates='q_warm acceleration stored in next warm, velocity and position use implicit solved acceleration',
       equations=['a_w=inv(H) g_H+e_newton','a_i=inv(K)(g_K+J^T (s-D J a_w))','dx=(h^2 a_i,h a_i,a_w)'],
       assumption='native M within pointwise ±1e-7 of ideal and native R within registered rounding error. Bounds on ideal M are a cover of A_R/32.',
       gains_table='component_gains.csv',gains_sha256=digest(ROOT/'terminal_invariance/component_gains.csv'),sources=sources,
       independent_whole_native_inclusion=False))
    print('verified conditional signed inverse residual norms',rhoH,rhoK)
if __name__=='__main__':main()
