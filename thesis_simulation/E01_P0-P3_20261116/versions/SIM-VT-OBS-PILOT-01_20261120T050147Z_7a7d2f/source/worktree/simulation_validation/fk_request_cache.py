"""Exact FK memoization for one frozen, non-actuating observation search.

Model snapshots are immutable and input checks still run on every call.
Deep copies within the same search share that snapshot/cache. No poses,
measurements, verdicts or cache entries survive a request.
"""
from collections import OrderedDict
from copy import deepcopy
import numpy as np

from alicia_flexible_grasp.robot.observation_path_guard import (
    SerialUrdfFk, ObservationPathError, _array)


def frozen_array(value):
    value=np.asarray(value)
    return np.frombuffer(value.tobytes(),dtype=value.dtype).reshape(value.shape)


class RequestFkCache(SerialUrdfFk):
    def __init__(self,original,capacity=512):
        if type(original) is not SerialUrdfFk or type(capacity) is not int or not 1<=capacity<=1024:
            raise ValueError('one exact source FK and bounded request cache required')
        expected={'model_sha256','base_frame','tool_frame','names','chain','limits','finger_cad_model'}
        if set(original.__dict__)!=expected:
            raise ValueError('unsupported source FK snapshot fields')
        values=deepcopy(original.__dict__)
        values['chain']=tuple((frozen_array(origin),index,None if axis is None else frozen_array(axis))
                              for origin,index,axis in values['chain'])
        values['limits']=frozen_array(values['limits'])
        self.__dict__.update(values,_cache=OrderedDict(),_capacity=capacity,
                             _counts={'hits':0,'misses':0},_sealed=True)

    def __setattr__(self,name,value):
        if getattr(self,'_sealed',False):
            raise AttributeError('request FK model snapshot is immutable')
        object.__setattr__(self,name,value)

    def __deepcopy__(self,memo):
        memo[id(self)]=self
        return self

    def __call__(self,positions):
        # These are the original __call__ validation expressions/messages.
        q=_array(positions,len(self.names),'FK joints')
        if np.any(q<self.limits[:,0]) or np.any(q>self.limits[:,1]):
            raise ObservationPathError('commanded spline exceeds unchanged URDF joint limits')
        key=q.tobytes()
        if key in self._cache:
            self._counts['hits']+=1;self._cache.move_to_end(key)
            return self._cache[key].copy()
        self._counts['misses']+=1
        result=SerialUrdfFk.__call__(self,q)
        self._cache[key]=frozen_array(result)
        if len(self._cache)>self._capacity:self._cache.popitem(last=False)
        return result

    def statistics(self):
        return dict(self._counts,entries=len(self._cache),capacity=self._capacity,
                    lifetime='single original measured request',execution_authority=False)
