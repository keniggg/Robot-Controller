"""Directed rational spectral bounds for each matrix passed to factorization, using the inherited same-state Taylor range."""
import csv,json,hashlib,math,sys
from pathlib import Path
from fractions import Fraction as F
import numpy as np
R=Path(__file__).resolve().parents[1];V=R.parent;E=next(V.glob('SIM-VT-ROBUST-06E_*'))
C=R/'crb_analysis'; J=R/'roundoff_joint_bounds/joint_coefficient_error.json'
src=E/'terminal_candidates/warm_model_coefficients.csv'
rows=list(csv.DictReader(src.open(encoding='utf-8-sig')));t={(r['quantity'],int(r['i']),int(r['j'])):list(map(lambda k:F(float(r[k])),['lower','upper'])) for r in rows}
m=json.loads(J.read_text());model=json.loads((E/'nonlinear_invariance/compiled.json').read_text());s=np.load(E/'terminal_candidates/shapes.npz')
assert np.all(s['center'][8:]==0) and np.array_equal(s['center'][:8],model['center']) and np.all(s['refs'][:,1:]==model['reference'][1:])
def sha(p):return hashlib.sha256(p.read_bytes()).hexdigest()
def up(x):return float(np.nextafter(float(x),np.inf))
def dn(x):return float(np.nextafter(float(x),-np.inf))
def ldl(a):
 n=len(a);d=[];l=[[F(0)]*n for _ in range(n)]
 for j in range(n):
  z=a[j][j]-sum(l[j][k]**2*d[k] for k in range(j))
  if z<=0:return None
  d.append(z);l[j][j]=1
  for i in range(j+1,n):l[i][j]=(a[i][j]-sum(l[i][k]*d[k]*l[j][k] for k in range(j)))/z
 return d
def sqrt_up(f):
 q=up(math.sqrt(float(f)))
 while F(q)**2<f:q=float(np.nextafter(q,np.inf))
 return F(q)
U=F(1,2**53);tiny=F(1,2**1074);h=F(model['timestep']);rg=t['R',0,0];errR=F(m['R_abs']);errD=F(m['D_abs'])
klo,khi=1/rg[1],1/rg[0]
def matrix(kind):
 ranges=[];errs=[]
 for i in range(8):
  r=[];e=[]
  for j in range(8):
   l,b=t['M',i,j];a=F(m['mass_abs'][i][j])
   if kind=='implicitfast_mass' and i==j:
    c=h*F(model['damps'][i]);l+=c;b+=c;a+=U*abs(c)+tiny
    a+=U*(max(abs(l),abs(b))+a)+tiny
   if kind=='constrained_hessian' and min(i,j)>=6:
    l+=klo;b+=khi;a+=errD
    # no accumulation from inactive exact zeros, account for final addition to native qM
    a+=U*(max(abs(l),abs(b))+a)+tiny
   r.append((l-a,b+a));e.append(a)
  ranges.append(r);errs.append(e)
 n=8;c=[[(l+h)/2 for l,h in row] for row in ranges];rr=[[(h-l)/2 for l,h in row] for row in ranges]
 assert c==list(map(list,zip(*c))) and rr==list(map(list,zip(*rr)))
 lam=np.linalg.eigvalsh(np.array(c,float));ll=F(float(lam[0]*(1-1e-9)));hh=F(float(lam[-1]*(1+1e-9)))
 pd=ldl([[c[i][j]-(ll if i==j else 0) for j in range(n)] for i in range(n)])
 pd2=ldl([[(hh if i==j else 0)-c[i][j] for j in range(n)] for i in range(n)]);assert pd and pd2
 # Frobenius radius is exact up to rational sqrt enclosure, covers every symmetric realization.
 rad=sqrt_up(sum(y*y for row in rr for y in row));lower=ll-rad;upper=hh+rad
 assert lower>0
 return dict(frozen_input='native packed 8-DOF mass' if kind=='packed_mass' else ('symmetric stored mass plus exact one-row equality Hessian' if kind=='constrained_hessian' else 'packed mass minus h times native derivative (-diagonal velocity gain)'),
  enclosure_method='exact rational center LDL for two spectral shifts, Weyl with outward Frobenius bound of whole symmetric interval',native_lambda_min_lower=dn(lower),
  native_lambda_max_upper=up(upper),kappa_2_upper=up(upper/lower),center_lower_proof_min_pivot=dn(min(pd)),center_upper_proof_min_pivot=dn(min(pd2)),
  symmetric_frobenius_perturbation=up(rad),exact_spectral_lower_shift=dn(ll),exact_spectral_upper_shift=up(hh),
  factor_input_abs=[[up(item) if item else 0 for item in row] for row in errs])
out={kind:matrix(kind) for kind in ['packed_mass','constrained_hessian','implicitfast_mass']}
kr=json.loads((C/'crb_matrix_roundoff.json').read_text());kr.update(matrix_properties=out,native_symmetry={'exact_as_stored':True,'absolute_antisymmetry':0,'reason':'each triangular entry is computed once in mj_crb; mj_fullM mirrors the identical stored mass, with zero other finger/finger entry'},source_sha256=sha(Path(__file__)),analytic_band_sha256=sha(src),transfer_sha256=sha(J))
(C/'crb_matrix_roundoff.json').write_text(json.dumps(kr,indent=2));print([(k,v['native_lambda_min_lower'],v['kappa_2_upper']) for k,v in out.items()])
