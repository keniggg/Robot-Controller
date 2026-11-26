"""Outward interval operations with paired absolute forward-error bounds for binary64.
Every numeric bound is itself rounded outwards; intervals are real-valued input enclosures.
"""
from fractions import Fraction as Q
from math import isfinite,sqrt
import numpy as np
def up(x): return float(np.nextafter(float(x),np.inf))
def dn(x): return float(np.nextafter(float(x),-np.inf))
def ceilq(x):
    y=float(x);return up(y) if Q(y)<x else y
def floorq(x):return -ceilq(-x)
def rounderr(m):return up(up(m*2**-53)+float.fromhex('0x0.0000000000001p-1022'))
def ua(a,b):return up(a+b)
def um(a,b):return up(a*b)
def iv(x):return (float(x),float(x))
def add(a,b):return (dn(a[0]+b[0]),up(a[1]+b[1]))
def neg(a):return (-a[1],-a[0])
def mul(a,b):
    c=[v*w for v in a for w in b];return dn(min(c)),up(max(c))
def inv(a):
    assert a[0]>0
    return dn(1/a[1]),up(1/a[0])
def mag(a):return max(abs(a[0]),abs(a[1]))
def expand(a,e):return dn(a[0]-e),up(a[1]+e)
def sm(v):
    t=0.
    for x in v:t=ua(t,x)
    return t
def sqrtup(v):return ceilq(Q(up(sqrt(v)))) if v>0 else 0.
def vector_norm(v):return sqrtup(sm([um(a,a) for a in v]))
class Pair:
    def __init__(self,a,err=0.):
        self.x=a if isinstance(a,tuple) else iv(a)
        self.e=err
    @staticmethod
    def operation(v,e):
        return Pair(v,ua(e,rounderr(ua(mag(v),e))))
    def __add__(a,b):
        return Pair.operation(add(a.x,b.x),ua(a.e,b.e))
    def __neg__(a):return Pair(neg(a.x),a.e)
    def __sub__(a,b):return a+(-b)
    def __mul__(a,b):
        err=sm([um(mag(a.x),b.e),um(mag(b.x),a.e),um(a.e,b.e)])
        return Pair.operation(mul(a.x,b.x),err)
    def __truediv__(a,b):
        assert b.x[0]>b.e
        v=mul(a.x,inv(b.x));err=up(ua(a.e,um(mag(v),b.e))/dn(b.x[0]-b.e))
        return Pair.operation(v,err)
def matrix_abs_inverse(A):
    """Krawczyk comparison with a nonnegative componentwise verified supersolution."""
    n=len(A);mid=np.array([[(a+b)*.5 for a,b in row]for row in A]);B=np.linalg.inv(mid)
    err=[]
    for i in range(n):
        row=[]
        for j in range(n):
            t=iv(1 if i==j else 0)
            for k in range(n):t=add(t,neg(mul(iv(B[i,k]),A[k][j])))
            row.append(mag(t))
        err.append(row)
    gamma=max(map(sm,err));assert gamma<1
    upper=[];norm_floor=dn(1.-gamma)
    for j in range(n):
        v=[up(max(abs(x) for x in B[:,j])/norm_floor)]*n
        for _ in range(7):
            v=[ua(abs(B[i,j]),sm([um(err[i][k],v[k]) for k in range(n)]))for i in range(n)]
        upper.append(v)
    return np.array(upper).T.tolist(),gamma
def mv(mat,v):return [sm([um(a,b)for a,b in zip(row,v)])for row in mat]
def weighted_upper(weight,scale,v):
    z=[up(x/d) for x,d in zip(v,scale)]
    return sqrtup(sm([um(z[i],sm([um(abs(float(w)),b)for w,b in zip(row,z)]))for i,row in enumerate(weight)]))
