"""Recreate the numeric Taylor input using measured MJB fields plus a proved shape generator."""
from pathlib import Path
from fractions import Fraction
import hashlib,json
import numpy as np
import mpmath as mp

def reconstruct(base,primary):
    old=(base/'inputs/E/interval_branch_bound/model_A.dat').read_bytes()
    oldvals=np.array([float(v) for v in old.splitlines()])
    m=json.loads((primary/'matched_06E_dynamics.json').read_bytes())
    shape=np.load(base/'inputs/E/terminal_candidates/shapes.npz',allow_pickle=False)
    v=[];iv=mp.iv;iv.dps=72
    def val(x):
        f=Fraction(float(x));return iv.mpf(f.numerator)/iv.mpf(f.denominator)
    def end(x):return [np.nextafter(float(x.a),-np.inf),np.nextafter(float(x.b),np.inf)]
    def add(a):v.extend(np.asarray(a).ravel().tolist())
    def rot(q):
        w,x,y,z=map(val,q);s=w*w+x*x+y*y+z*z
        return [[end(t) for t in row] for row in ((1-2*(y*y+z*z)/s,2*(x*y-z*w)/s,2*(x*z+y*w)/s),(2*(x*y+z*w)/s,1-2*(x*x+z*z)/s,2*(y*z-x*w)/s),(2*(x*z-y*w)/s,2*(y*z+x*w)/s,1-2*(x*x+y*y)/s))]
    for k in ('parent','axis','pos','ipos','mass','inertia'):add(m[k])
    for k in ('quat','iquat'):add([rot(x) for x in m[k]])
    for j in range(6):
        x=val(0. if j==0 else m['center'][j]);add(end(iv.sin(x)));add(end(iv.cos(x)))
    for a in [m['gravity'],m['gains'],m['damps'],m['center'],m['reference'],m['eq_solimp'][0],m['eq_solref'][0],m['diag'],m['timestep']]:add(a)
    # The generator is a proof parameter. Check its domain coverage anew, rather than
    # relying on numerical Cholesky re-generation with a particular host BLAS.
    ng=24*24;start=len(v);G=oldvals[start:start+ng].reshape(24,24);D=shape['D'];P=shape['A_P'];R0=float(shape['A_R'])
    L=iv.matrix([[val(G[i,j])/val(D[i]) for j in range(24)] for i in range(24)])
    PP=iv.matrix([[val(x) for x in row] for row in P]);M=L.T*PP*L-iv.eye(24)*val(R0)**2
    piv=[];low=iv.eye(24)
    for i in range(24):
        z=M[i,i]-sum(low[i,k]**2*piv[k] for k in range(i));assert z.a>0;piv.append(z)
        for j in range(i+1,24):
            low[j,i]=(M[j,i]-sum(low[i,k]*low[j,k]*piv[k] for k in range(i)))/z
    assert np.array_equal(G[7,1:],-G[6,1:])
    for a in [G,D,shape['A'],shape['A_W'],shape['A_R'],shape['A_rho']]:add(a)
    data=('\n'.join(format(x,'.17g') for x in v)+'\n').encode()
    assert len(v)==len(oldvals) and data==old,('numeric model serialization differs',[(i,x,y) for i,(x,y) in enumerate(zip(data.splitlines(),old.splitlines())) if x!=y][:4])
    return {'serialized_values':len(v),'generator_offset':start,'generator_slots':ng,'generator_min_positive_ldl':min(float(z.a) for z in piv),'datum_exact_bytes':True,'sha256':hashlib.sha256(data).hexdigest()}
