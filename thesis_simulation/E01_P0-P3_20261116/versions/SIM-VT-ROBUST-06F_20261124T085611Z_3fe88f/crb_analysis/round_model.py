"""Ideal intervals and same-point native perturbation: shared cinert/cdof error symbols, plus interval remainder.

Arithmetic also allows contraction into one FMA. Dot helpers add worst-order local gamma bounds.
The enclosure computation uses inflated nonnegative arithmetic and outward endpoints.
"""
import math, numpy as np,itertools
U=2**-53;N=128;GUARD=1+2**-42
LOW=lambda x:float(np.nextafter(float(x),-np.inf))
HIGH=lambda x:float(np.nextafter(float(x),np.inf))
def grow(x):return (x*GUARD+1e-290) if x else 0.
def gamma(n):return grow(n*U/(1-n*U))
def mag(l,h):return max(abs(l),abs(h))
class X:
 __slots__=['l','h','a','b','e']
 def __init__(self,l,h=None,a=None,b=0):
  self.l=float(l);self.h=float(l if h is None else h);self.a=a;self.b=float(b)
  self.e=grow((np.sum(abs(a)) if a is not None else 0.)+b)
 @property
 def m(self):return self.l+(self.h-self.l)/2
 @property
 def w(self):return grow(max(self.m-self.l,self.h-self.m))
 @property
 def v(self):return mag(self.l,self.h)
 def pure(self,x):return self.l==self.h==x and self.e==0.
 def reset(self,e):return X(self.l,self.h,None,e)
 def extra(self,e):return X(self.l,self.h,self.a,grow(self.b+e))
 def __neg__(self):return X(-self.h,-self.l,None if self.a is None else -self.a,self.b)
 def __add__(self,y):
  y=x(y)
  if self.pure(0):return y
  if y.pure(0):return self
  l=LOW(self.l+y.l);h=HIGH(self.h+y.h);a=cadd(self.a,y.a)
  e=grow(self.b+y.b+gamma(3)*(self.e+y.e)+U*(mag(l,h)+self.e+y.e))
  return X(l,h,a,e)
 __radd__=__add__
 def __sub__(self,y):return self+(-x(y))
 def __rsub__(self,y):return x(y)+(-self)
 def __mul__(self,y):
  y=x(y)
  if self.pure(0) or y.pure(0):return X(0)
  if self.pure(1):return y
  if self.pure(-1):return -y
  if y.pure(1):return self
  if y.pure(-1):return -self
  v=[self.l*y.l,self.l*y.h,self.h*y.l,self.h*y.h];l=LOW(min(v));h=HIGH(max(v))
  aa=cadd(None if self.a is None else self.a*y.m,None if y.a is None else y.a*self.m)
  absfan=self.e*y.v+y.e*self.v
  ee=grow(self.b*abs(y.m)+y.b*abs(self.m)+self.e*y.w+y.e*self.w+self.e*y.e+gamma(4)*absfan+U*(mag(l,h)+absfan+self.e*y.e))
  return X(l,h,aa,ee)
 __rmul__=__mul__
 def reciprocal(self):
  assert self.l>0 and self.l-self.e>0 and self.a is None
  lo=LOW(1/self.h);hi=HIGH(1/self.l)
  e=grow(self.e/(self.l*(self.l-self.e))+U/(self.l-self.e))
  return X(lo,hi,None,e)
 def symbol(self,k):
  if not self.e:return self
  a=np.zeros(N);a[k]=self.e
  return X(self.l,self.h,a,0)
def cadd(a,b):
 if a is None:return b
 if b is None:return a
 return a+b
def x(a):
 return a if isinstance(a,X) else X(a)
def zero(n):return [X(0) for _ in range(n)]
def add(a,b):return [x(u)+v for u,v in zip(a,b)]
def sub(a,b):return [x(u)-v for u,v in zip(a,b)]
def scale(a,c):return [x(t)*c for t in a]
def dot(a,b):
 terms=[x(u)*v for u,v in zip(a,b)];z=sum(terms,X(0))
 # Additional allowance for any different grouping or FMA in the pinned helper.
 m=sum(t.v+t.e for t in terms);return z.extra(gamma(2*len(a)+2)*m)
def cross(a,b):return [sumproducts([(a[i],b[j]),(-x(a[j]),b[i])]) for i,j in [(1,2),(2,0),(0,1)]]
def mv(A,b):return [dot(a,b) for a in A]
def qmul(a,b):
 i,j,k,l=a;f,g,h,m=b
 return [i*f-j*g-k*h-l*m,i*g+j*f+k*m-l*h,i*h-j*m+k*f+l*g,i*m+j*h-k*g+l*f]
def asize(a):return x(a).v+x(a).e
def sumproducts(terms):
 # Same-rounded-input sum under any parenthesization, SIMD order, or FMA.
 z=sum((x(a)*b for a,b in terms),X(0))
 return z.extra(gamma(2*len(terms)+2)*grow(sum(asize(a)*asize(b) for a,b in terms)))
def rot(q,v):
 w=q[0];p=q[1:]
 t=[sumproducts([(w,v[i]),(p[j],v[k]),(-p[k],v[j])]) for i,j,k in [(0,1,2),(1,2,0),(2,0,1)]]
 return [sumproducts([(v[i],1),(2*p[j],t[k]),(-2*p[k],t[j])]) for i,j,k in [(0,1,2),(1,2,0),(2,0,1)]]
def mat(q):
 a,b,c,d=q
 t=sumproducts
 return [[t([(a,a),(b,b),(-c,c),(-d,d)]),2*t([(b,c),(-a,d)]),2*t([(b,d),(a,c)])],
         [2*t([(b,c),(a,d)]),t([(a,a),(-b,b),(c,c),(-d,d)]),2*t([(c,d),(-a,b)])],
         [2*t([(b,d),(-a,c)]),2*t([(c,d),(a,b)]),t([(a,a),(-b,b),(-c,c),(d,d)])]]
def inert(mat,dif,I,m):
 r=[]
 for i,j in [(0,0),(1,1),(2,2),(0,1),(0,2),(1,2)]:
  c=dot(mat[i],[(z*w) for z,w in zip(mat[j],I)])
  if i==j:c=c+m*sum((dif[t]*dif[t] for t in range(3) if t!=i),X(0))
  else:c=c-(m*dif[i])*dif[j]
  r.append(c)
 return r+scale(dif,m)+[x(m)]
def inertvec(i,v):
 a,b,c,d,e,f,g,h,j,k=i;z0,z1,z2,z3,z4,z5=v
 terms=[[(a,z0),(d,z1),(e,z2),(-j,z4),(h,z5)],[(d,z0),(b,z1),(f,z2),(j,z3),(-g,z5)],[(e,z0),(f,z1),(c,z2),(-h,z3),(g,z4)],[(j,z1),(-h,z2),(k,z3)],[(g,z2),(-j,z0),(k,z4)],[(h,z0),(-g,z1),(k,z5)]]
 return [sumproducts(t) for t in terms]
def xmotion(v,t):return cross(v[:3],t[:3])+add(cross(v[:3],t[3:]),cross(v[3:],t[:3]))
def xforce(v,t):return add(cross(v[:3],t[:3]),cross(v[3:],t[3:]))+cross(v[:3],t[3:])
