"""Invocation-local memoization of the unmodified pure Bernstein enclosure.

Full coefficient bytes, dtype, shape and interval bind a cache key. All source
validators still execute. Other threads always call the original function.
"""
from collections import OrderedDict
from contextlib import contextmanager
import threading
import numpy as np

_lock = threading.RLock()


@contextmanager
def exact_derivative_bound_cache(*, capacity=65536, prewarm=False):
    from alicia_flexible_grasp.robot import observation_tracking_contract as source
    if type(capacity) is not int or not 1 <= capacity <= 65536:
        raise ValueError('bounded exact-input cache capacity required')
    with _lock:
        original=source._polynomial_bounds;owner=threading.get_ident()
        original_derivatives=source.command_derivative_bounds
        # A source command can contain thousands of segments. The old 8192
        # entries evicted the first proof before the identical second proof.
        # This finite, invocation-local bound fits the measured memory budget;
        # it changes neither the arithmetic nor any source validator.
        cache=OrderedDict();stats=dict(hits=0,misses=0,capacity=capacity,peak_entries=0,
            prewarm=bool(prewarm),precomputed_entries=0,batched_original_calls=0,
            computation='original _polynomial_bounds',all_source_validators_executed=True)
        def key_for(array,lo,hi):
            return (array.dtype.str,array.shape,array.tobytes(),float(lo).hex(),float(hi).hex())
        def put(key,value):
            cache[key]=tuple(v.copy() for v in value)
            if len(cache)>stats['capacity']:cache.popitem(last=False)
            stats['peak_entries']=max(stats['peak_entries'],len(cache))
        def bounded(power,lo,hi):
            if threading.get_ident()!=owner:return original(power,lo,hi)
            array=np.asarray(power)
            key=key_for(array,lo,hi)
            if key in cache:
                stats['hits']+=1;value=cache.pop(key);cache[key]=value
            else:
                stats['misses']+=1;value=original(power,lo,hi)
                put(key,value)
            return tuple(v.copy() for v in value)
        def warm_derivatives(plan,hold):
            # Cache ONLY pure arithmetic. The unchanged source derivative
            # validator still visits every segment and interval and performs
            # every structure/finite/limit check. Each joint is an independent
            # row of the original _polynomial_bounds; joining rows does not
            # change its arithmetic order, subdivision, or rounding reserve.
            points=list(plan.joint_trajectory.points)
            n=len(plan.joint_trajectory.joint_names)
            if not 2<=len(points)<=4096 or not 1<=n<=64:return
            times=[float(p.time_from_start.to_sec()) for p in points]
            first=next(i for i,t in enumerate(times) if t>0.)
            pairs=[(hold,points[first],times[first])]
            pairs += [(points[i],points[i+1],times[i+1]-times[i])
                      for i in range(first,len(points)-1)]
            powers={4:{},5:{}}
            for start,end,duration in pairs:
                c=source.segment_coefficients(start,end,duration,n)
                v=c[:,1:]*np.arange(1,c.shape[1])/duration
                a=v[:,1:]*np.arange(1,v.shape[1])/duration
                for power in (v,a):
                    if not np.isfinite(power).all():return
                    powers[power.shape[1]][power.tobytes()]=power
            grid=np.linspace(0.,1.,17)
            for group in powers.values():
                for lo,hi in zip(grid[:-1],grid[1:]):
                    missing=[(key_for(power,lo,hi),power) for power in group.values()
                             if key_for(power,lo,hi) not in cache]
                    if not missing:continue
                    stacked=np.concatenate([power for _,power in missing],axis=0)
                    low,high=original(stacked,lo,hi)
                    stats['batched_original_calls']+=1
                    for i,(key,_) in enumerate(missing):
                        put(key,(low[i*n:(i+1)*n],high[i*n:(i+1)*n]))
                        stats['precomputed_entries']+=1
        def derivatives(plan,hold):
            if threading.get_ident()==owner:
                try:warm_derivatives(plan,hold)
                except (ValueError,IndexError,StopIteration,TypeError,AttributeError):
                    # Invalid source structure must get the original error,
                    # not turn this optional optimization into a new verdict.
                    pass
            return original_derivatives(plan,hold)
        source._polynomial_bounds=bounded
        if prewarm:source.command_derivative_bounds=derivatives
        try:yield stats
        finally:
            source._polynomial_bounds=original
            source.command_derivative_bounds=original_derivatives
