"""Interval LDL certificates of all directional quadratic implications and ellipsoid support functions."""
from common import *
from fractions import Fraction
import mpmath as mp
import numpy as np
iv=mp.iv; iv.dps=80
def n(x):
    a=Fraction(float(x))
    return iv.mpf(a.numerator)/iv.mpf(a.denominator)
def lo(x): return float(np.nextafter(float(x.a),-np.inf))
def hi(x): return float(np.nextafter(float(x.b),np.inf))
def ivmat(A):return iv.matrix([[n(v) for v in r] for r in A])
def ldl(H):
    size=H.rows;L=iv.eye(size);piv=[]
    for k in range(size):
        val=H[k,k]-sum(L[k,j]**2*piv[j] for j in range(k))
        if lo(val)<=0:raise ValueError(('positive pivot unavailable',k,lo(val),hi(val)))
        piv.append(val)
        for i in range(k+1,size):
            L[i,k]=(H[i,k]-sum(L[i,j]*L[k,j]*piv[j] for j in range(k)))/val
    return L,piv
def norm_support(L,p,b):
    y=[]
    for i,bi in enumerate(b):y.append(bi-sum(L[i,j]*y[j] for j in range(i)))
    return iv.sqrt(sum((v*v if lo(v)>0 or hi(v)<0 else abs(v)**2)/pj for v,pj in zip(y,p)))
def main():
    pol=read(D/'settling_criteria/policy.json');dom=read(C/'geometry_binding/local_safe_domain.json')
    allrec={};limits=[];bad=[];shared={}
    for file in ['design_parameters','quiet_parameters']:
        with np.load(N/(file+'.npz')) as f:
            d=f['D'];A=f['A'];xc=f['center'];refs=f['refs']
            ds=list(map(n,d));ai=ivmat(A)
            Ai=iv.matrix([[ai[i,j]*ds[j]/ds[i] for j in range(24)] for i in range(24)])
            for key in [x[:-2] for x in f.files if x.endswith('_P')]:
                P=f[key+'_P'];W=f[key+'_W'];g,R=f[key+'_gamma_R'];gamma=n(g);ri=n(R);pid=hashlib.sha256(P.tobytes()).hexdigest()
                if pid not in shared:
                    Pi=ivmat(P);Wi=ivmat(W)
                    Q=gamma**2*Pi-Ai.T*Pi*Ai
                    H=iv.matrix(48);G=Ai.T*Pi
                    for i in range(24):
                        for j in range(24):
                            H[i,j]=Q[i,j];H[i,j+24]=-G[i,j];H[i+24,j]=-G[j,i];H[i+24,j+24]=Wi[i,j]-Pi[i,j]
                    lp,pp=ldl(Pi);_,piv=ldl(H);_,qv=ldl(Q)
                    shared[pid]=lp,pp,min(map(lo,piv)),min(map(lo,qv))
                lp,pp,blockp,qp=shared[pid]
                diag=[];units=np.eye(24);refroom=np.minimum(xc[:8]-dom['lower'],np.asarray(dom['upper'])-xc[:8]);refroom[0]=min(refs[:,0].min()-dom['lower'][0],dom['upper'][0]-refs[:,0].max())
                defs=[('q'+str(i),units[i],float(refroom[i]),'geometry') for i in range(8)]
                defs += [('v'+str(i),units[8+i],v,'speed') for i,v in enumerate(pol['arm_speed_rad_s']+pol['finger_speed_m_s'])]
                defs += [('warm'+str(i),units[16+i],None,'solver_warmstart') for i in range(8)]
                defs += [('common_v',(units[14]+units[15])/2,pol['common_speed_m_s'],'speed'),('diff_v',(units[15]-units[14])/2,pol['differential_speed_m_s'],'speed'),
                         ('relative_slide_v',units[15]-units[14],pol['relative_slider_speed_m_s'],'speed'),
                         ('equality_q',units[6]+units[7],pol['coupling_residual_m'],'residual')]
                defs += [('span_q'+str(i),2*units[i],v,'peak_to_peak_drift_from_any_two_in_set') for i,v in enumerate(pol['maximum_drift_by_axis'])]
                invP=np.linalg.inv(P)
                for name,vector,cap,group in defs:
                    b=[ds[j]*n(vector[j]) for j in range(24)];sv=ri*norm_support(lp,pp,b)
                    origin=abs(n(xc[6])+n(xc[7])) if name=='equality_q' else n(0)
                    bound=hi(sv+origin)
                    row=dict(candidate=key,observable=name,kind=group,support_upper=bound,cap=cap,
                             passes=None if cap is None else bound<=cap)
                    limits.append(row);diag.append(row)
                    if cap is not None and lo(sv+origin)>cap and group=='speed':
                        bvec=vector*d;direction=invP@bvec
                        x=xc+d*.99999*R/np.sqrt(direction@P@direction)*direction
                        frac=sum(Fraction(float(t))*Fraction(float(u)) for t,u in zip(x,vector))
                        zv=[(Fraction(float(t))-Fraction(float(u)))/Fraction(float(v)) for t,u,v in zip(x,xc,d)]
                        exact=sum(zv[i]*sum(Fraction(float(a))*zz for a,zz in zip(r,zv)) for i,r in enumerate(P))
                        assert exact<Fraction(float(R))**2 and abs(frac)>Fraction(float(cap))
                        bad.append(dict(candidate=key,property=name,error='inside_true_set_but_speed_exceeds_policy',value=float(frac),limit=cap,
                            input_quadratic_ratio=float(exact/Fraction(float(R))**2),state=json.dumps(x.tolist()),scope='analytic velocity witness; no integrator'))
                allrec[key]=dict(radius=float(R),rho=float(g),minimum_positive_pivot_P=min(map(lo,pp)),minimum_positive_pivot_Q=qp,
                    minimum_positive_pivot_full_48_schur=blockp,global_schur_budget_lower=lo((1-gamma**2)*ri**2),
                    frozen_reference_count=247,geometry_support_pass=all(v['passes'] for v in diag if v['kind']=='geometry'),
                    all_velocity_support_pass=all(v['passes'] for v in diag if v['kind']=='speed'),
                    all_peak_to_peak_drift_support_pass=all(v['passes'] for v in diag if 'drift' in v['kind']),
                    equality_residual_support_pass=next(v['passes'] for v in diag if v['observable']=='equality_q'),
                    global_Fh_remainder_upper=None,full_native_invariance=False)
    csvout(N/'all_axis_support.csv',limits);csvout(N/'quietness_counterexamples.csv',bad)
    dump(N/'schur_certificates.json',dict(identities={str(p):sha(p) for p in [D/'settling_criteria/policy.json',N/'design_parameters.npz',N/'quiet_parameters.npz']},
        result=allrec,form='For every z,e, V(Az+e) <= rho^2 V(z) + e^T W e by positive interval LDL of 48x48 Schur block. e is the full true nonlinear residual, including center drift and binary rounding. Statement valid for all fibers because e is measured against the same stored real matrix.',interval_decimal_digits=80,
        support_proof='radius * sqrt(b^T P^-1 b) from outward 80-digit LDL and substitution; angular units rad, slider SI metres; coupling adds exact absolute center value; arbitrary pair drift uses diameter.',
        full_domain_native_defect=None,point_witnesses_separate=True))
if __name__=='__main__':main()
