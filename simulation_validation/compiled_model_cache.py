"""Bounded immutable compilation reuse, with an independent model per caller.

Only exact XML/asset identities can hit. A returned model is always a native
deep copy; no MjData, robot state, trajectory or verdict is cached here.
"""
from collections import OrderedDict
from copy import copy
import hashlib
import time


class CompiledModelCache:
    def __init__(self, loader, *, capacity=2):
        if type(capacity) is not int or not 1<=capacity<=2:
            raise ValueError('bounded model cache capacity required')
        self.loader=loader;self.capacity=capacity;self.entries=OrderedDict()

    def load(self, path, assets):
        xml_hash=hashlib.sha256(path.read_bytes()).hexdigest()
        key=(xml_hash,tuple(sorted(assets.items())))
        began=time.perf_counter_ns();hit=key in self.entries
        if hit:template=self.entries.pop(key)
        else:template=self.loader(str(path))
        self.entries[key]=template
        while len(self.entries)>self.capacity:self.entries.popitem(last=False)
        compiled_ns=time.perf_counter_ns()-began
        began=time.perf_counter_ns();model=copy(template)
        if model is template:raise RuntimeError('model native copy is not independent')
        return model,dict(exact_xml_sha256=xml_hash,cache_hit=hit,
            compilation_or_lookup_sec=compiled_ns/1e9,independent_copy_sec=(time.perf_counter_ns()-began)/1e9,
            entries=len(self.entries),maximum_entries=self.capacity,state_cached=False,
            source_assets_revalidated_by_evaluator=True)
