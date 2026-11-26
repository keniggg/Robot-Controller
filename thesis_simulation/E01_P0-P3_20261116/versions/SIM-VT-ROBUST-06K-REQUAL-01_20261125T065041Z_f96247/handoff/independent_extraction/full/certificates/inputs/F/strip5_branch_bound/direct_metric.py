"""80-decimal directed LDL checks for linear contraction in P and joint Schur inequality."""
from pathlib import Path
from fractions import Fraction
import mpmath as mp
import numpy as np
import json,hashlib
O=Path(__file__).resolve().parent
PARENT=O.parent.parent/'SIM-VT-ROBUST-06E_20261124T065303Z_32d678'
def n(v):
    f=Fraction(float(v));return mp.iv.mpf(f.numerator)/f.denominator
def lower(v):return float(np.nextafter(float(v.a),-np.inf))
def pivots(H):
    L=mp.iv.eye(H.rows);d=[]
    for j in range(H.rows):
        val=H[j,j]-sum(L[j,k]**2*d[k] for k in range(j))
        assert lower(val)>0,(j,val)
        d.append(val)
        for i in range(j+1,H.rows):
            L[i,j]=(H[i,j]-sum(L[i,k]*L[j,k]*d[k] for k in range(j)))/val
    return [lower(z) for z in d]
def main():
    iv=mp.iv;iv.dps=80;path=PARENT/'terminal_candidates/shapes.npz';f=np.load(path)
    cv=lambda r:iv.matrix([[n(x) for x in row]for row in r])
    d=list(map(n,f['D']));A=cv(f['A']);L=iv.matrix([[A[i,j]*d[j]/d[i]for j in range(24)]for i in range(24)])
    P=cv(f['A_P']);W=cv(f['A_W']);G=L.T*P; rho=n(f['A_rho'])
    assert np.array_equal(f['A_P'],f['A_P'].T) and np.array_equal(f['A_W'],f['A_W'].T)
    # Choose an outward rational contraction strictly above calculated nominal eigenvalue.
    rd=iv.mpf(9926)/10000;op=pivots(rd**2*P-G*L)
    Q=rho**2*P-G*L;B=iv.matrix(48)
    for i in range(24):
        for j in range(24):B[i,j]=Q[i,j];B[i,j+24]=-G[i,j];B[i+24,j]=-G[j,i];B[i+24,j+24]=W[i,j]-P[i,j]
    block=pivots(B)
    out=dict(rho_direct_rational='9926/10000',rho_direct_upper=float(np.nextafter(float(rd.b),np.inf)),rho_schur=float(f['A_rho']),matrix_P_minimum_positive_pivot=min(pivots(P)),matrix_W_minimum_positive_pivot=min(pivots(W)),contraction_24_positive_pivots=op,schur_48_positive_pivots=block,source=str(path),source_hash=hashlib.sha256(path.read_bytes()).hexdigest(),decimal_digits=80,direct_domain='every normalized input z in P-ball, every yaw fiber; implied norm of A <= rho_direct',schur_theorem='For every z,e, norm_P(Az+e)^2 <= rho_schur^2 norm_P(z)^2 + norm_W(e)^2')
    (O/'direct_metric_certificate.json').write_text(json.dumps(out,indent=2)+'\n');print(min(op),min(block))
if __name__=='__main__':main()
