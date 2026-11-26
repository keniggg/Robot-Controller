"""Exact rational reference for finite quadratic-form boundary tests."""
from fractions import Fraction
def exact_v(z,P):
 t=[Fraction(float(i)) for i in z]
 return sum(v*sum(Fraction(float(a))*w for a,w in zip(row,t)) for v,row in zip(t,P))
