"""Tighter conservative derivative bounds for an explicit isolated contrast.

The original prefix clipping, direction predicate and thresholds are unchanged.
Only its derivative Bernstein conversion uses exact binary-rational arithmetic.
Position/bridge bounds and every later source gate retain their original code.
"""
from fractions import Fraction
from functools import update_wrapper
from types import FunctionType
import math
import numpy as np


def derivative_bounds(power,end=1.):
    from alicia_flexible_grasp.robot.actuation_bootstrap import _bounds
    a=np.asarray(power)
    if (a.ndim!=2 or not 1<=len(a)<=6 or a.dtype!=np.dtype('float64') or a.shape[1]!=5):
        return _bounds(power,end)
    if not np.isfinite(a).all() or not math.isfinite(end) or not 0.<end<=1.:
        raise ValueError('finite bounded source derivative polynomial required')
    degree=a.shape[1]-1
    intervals=[Fraction.from_float(float(t)) for t in np.linspace(0.,end,9)]
    lower=[];upper=[]
    for row in a:
        coefficients=[Fraction.from_float(float(x)) for x in row]
        lo_bound=None;hi_bound=None
        for lo,hi in zip(intervals,intervals[1:]):
            shifted=[(hi-lo)**k*sum((coefficients[j]*math.comb(j,k)*lo**(j-k)
                        for j in range(k,degree+1)),Fraction(0)) for k in range(degree+1)]
            bernstein=[sum((shifted[k]*Fraction(math.comb(i,k),math.comb(degree,k))
                            for k in range(i+1)),Fraction(0)) for i in range(degree+1)]
            current_low,current_high=min(bernstein),max(bernstein)
            lo_bound=current_low if lo_bound is None else min(lo_bound,current_low)
            hi_bound=current_high if hi_bound is None else max(hi_bound,current_high)
        # Exact conversion removes the shifted-basis arithmetic error. Retain
        # the source 128-epsilon safety factor for evaluating on this actual
        # interval, with an exact weighted coefficient norm and unit floor.
        norm=sum((abs(c)*intervals[-1]**i for i,c in enumerate(coefficients)),Fraction(0))
        rounding=Fraction(128,2**52)*max(Fraction(1),norm)
        low=float(lo_bound-rounding);high=float(hi_bound+rounding)
        if not math.isfinite(low) or not math.isfinite(high):
            raise ValueError('derivative enclosure outside finite representation')
        lower.append(float(np.nextafter(low,-np.inf)))
        upper.append(float(np.nextafter(high,np.inf)))
    return np.asarray(lower),np.asarray(upper)


def prefix_function():
    from alicia_flexible_grasp.robot.actuation_bootstrap import bounded_observation_prefix
    original=bounded_observation_prefix
    namespace=dict(original.__globals__);namespace['_bounds']=derivative_bounds
    replacement=FunctionType(original.__code__,namespace,original.__name__,original.__defaults__,original.__closure__)
    replacement.__kwdefaults__=original.__kwdefaults__
    return update_wrapper(replacement,original)


def install(output):
    import os
    from pathlib import Path
    import alicia_flexible_grasp.robot.moveit_planner as planner
    import alicia_flexible_grasp.robot.actuation_bootstrap as bootstrap
    from .evidence import reference,write_new
    if os.environ.get('INTEGRATED_SANDBOX')!='1':
        raise RuntimeError('explicit isolated prefix proof contrast required')
    original=planner.bounded_observation_prefix
    if original is not bootstrap.bounded_observation_prefix:
        raise ValueError('prefix proof owner already changed')
    replacement=prefix_function()
    write_new(Path(output),dict(kind='exact_binary_bernstein_prefix_derivative_proof',
        implementation=reference(__file__),original=reference(bootstrap.__file__),
        same_prefix_code=replacement.__code__ is original.__code__,
        position_clipping_and_bridge_bounds_unchanged=True,source_reversal_threshold_unchanged=True,
        coefficient_interval='eight original subintervals; exact binary-rational Bernstein convex hull',
        rounding='original 128 epsilon factor with exact actual-interval weighted norm and unit floor; float output rounded outward',
        physical_trajectory_changed=False,execution_authority=False))
    planner.bounded_observation_prefix=replacement
    def restore():
        if planner.bounded_observation_prefix is replacement:
            planner.bounded_observation_prefix=original
    return restore
