"""Explicit physical-time task domain, limited to frozen original modules.

No global time function is replaced. Simulation adapters, pipe deadlines,
network services and wall/CPU recorders retain the host clock. Only the actual
physics owner advances source time; sleeping never manufactures a step.
"""
import builtins
import json
import os
from pathlib import Path
import sys
import threading
import time
import types

from .evidence import reference,write_new


PREFIXES=('alicia_grasp_modes.','alicia_flexible_grasp.',
          '_alicia_original_','_simulation_original_')


class TaskClock:
    def __init__(self, now_ns, binding, output):
        if os.environ.get('INTEGRATED_SANDBOX')!='1':raise RuntimeError('kernel isolation required')
        if (set(binding)!={'source_epoch_ns','monotonic_origin_ns'}
                or any(type(v) is not int or v<=0 for v in binding.values())):
            raise ValueError('shared positive integer clock origin required')
        self.binding=dict(binding);self.now_ns=now_ns;self.output=Path(output)
        self.output.mkdir();self.saved=[];self.functions=set();self.module_names=set()
        self.imported_time_modules=set();self.lock=threading.RLock();self.closed=False
        self.wall_started=time.monotonic_ns();self.source_started=now_ns()
        manifest=Path(os.environ['INTEGRATED_SOURCE_MANIFEST'])
        self.sources=json.loads(manifest.read_bytes())['canonical_source_sha256']
        self.selection_cache={}
        self.proxy=types.SimpleNamespace(**{n:getattr(time,n) for n in dir(time) if not n.startswith('__')})
        self.proxy.time=lambda:self.now_ns()/1e9;self.proxy.time_ns=self.now_ns
        self.proxy.monotonic=self.monotonic;self.proxy.monotonic_ns=self.monotonic_ns
        self.proxy.perf_counter=self.monotonic;self.proxy.perf_counter_ns=self.monotonic_ns
        self.replacements=tuple((getattr(time,n),getattr(self.proxy,n))
            for n in ('time','time_ns','monotonic','monotonic_ns','perf_counter','perf_counter_ns'))
        self.old_import=builtins.__import__
        def scoped_import(name,globals=None,locals=None,fromlist=(),level=0):
            value=self.old_import(name,globals,locals,fromlist,level)
            if name=='time' and level==0 and self.selected(globals or {}):
                with self.lock:self.imported_time_modules.add(globals['__name__'])
                return self.proxy
            return value
        self.import_hook=scoped_import;builtins.__import__=scoped_import
        try:self.bind_loaded()
        except BaseException:
            builtins.__import__=self.old_import
            for owner,name,value in reversed(self.saved):setattr(owner,name,value)
            raise
        write_new(self.output/'configuration.json',dict(kind='explicit_simulation_task_clock',
            binding=self.binding,source=reference(__file__),source_manifest=reference(manifest),
            owner='actual parent mj_step via original source clock messages',
            original_task_numeric_limits_preserved=True,source_headers_preserved=True,
            production_files_modified=False,real_time_performance_accepted=False,
            original_diagnostics_clock='monotonic/performance durations in affected original modules are simulated durations',
            real_domains=['simulation adapters','IPC/network/native resource watchdogs','wall/CPU recorders'],
            sleep_behavior='real scheduler sleep or existing ROS source-time wait; neither advances physics'))

    def monotonic_ns(self):
        now=self.now_ns()
        if type(now) is not int or now<self.binding['source_epoch_ns']:
            raise ValueError('task clock before bound physical source origin')
        return self.binding['monotonic_origin_ns']+now-self.binding['source_epoch_ns']

    def monotonic(self):return self.monotonic_ns()/1e9

    def selected(self, values):
        name=values.get('__name__','');path=values.get('__file__')
        if not isinstance(name,str) or not name.startswith(PREFIXES):return False
        key=(name,path)
        if key not in self.selection_cache:
            canonical=str(Path(path).resolve()) if path else None
            if canonical not in self.sources:
                raise ValueError('task clock module outside frozen source manifest: '+name)
            self.selection_cache[key]=True
        return True

    def replacement(self,value):
        if value is time:return self.proxy
        for original,replacement in self.replacements:
            if value is original:return replacement
        return value

    def bind_function(self,fn):
        if not isinstance(fn,types.FunctionType) or id(fn) in self.functions:return
        if not self.selected(fn.__globals__):return
        self.functions.add(id(fn))
        for attr in ('__defaults__','__kwdefaults__'):
            old=getattr(fn,attr)
            if old is None:continue
            new=(tuple(self.replacement(v) for v in old) if attr=='__defaults__'
                 else {k:self.replacement(v) for k,v in old.items()})
            changed=(any(a is not b for a,b in zip(old,new)) if attr=='__defaults__'
                     else any(old[k] is not new[k] for k in old))
            if changed:
                self.saved.append((fn,attr,old));setattr(fn,attr,new)

    def bind_loaded(self):
        with self.lock:
            for name,module in list(sys.modules.items()):
                if not isinstance(module,types.ModuleType) or not self.selected(vars(module)):continue
                self.module_names.add(name)
                for key,value in list(vars(module).items()):
                    replacement=self.replacement(value)
                    if replacement is not value:
                        self.saved.append((module,key,value));setattr(module,key,replacement)
                    if isinstance(value,types.FunctionType):self.bind_function(value)
                    elif isinstance(value,type) and value.__module__==name:
                        for method in vars(value).values():
                            if isinstance(method,(classmethod,staticmethod)):method=method.__func__
                            if isinstance(method,property):
                                for fn in (method.fget,method.fset,method.fdel):self.bind_function(fn)
                            else:self.bind_function(method)

    def close(self, *, restore):
        if self.closed:return
        self.closed=True
        write_new(self.output/'results.json',dict(binding=self.binding,
            real_elapsed_sec=(time.monotonic_ns()-self.wall_started)/1e9,
            simulated_elapsed_sec=(self.now_ns()-self.source_started)/1e9,
            bound_modules=sorted(self.module_names),late_time_imports=sorted(self.imported_time_modules),
            bindings=[dict(owner=getattr(o,'__module__',getattr(o,'__name__','')),
                name=getattr(o,'__qualname__',''),attribute=a) for o,a,_ in self.saved],
            global_host_clock_replaced=False,real_time_performance_accepted=False))
        if restore:
            if builtins.__import__ is not self.import_hook:raise RuntimeError('task import owner changed')
            builtins.__import__=self.old_import
            for owner,name,value in reversed(self.saved):setattr(owner,name,value)
            # Newly imported functions captured the proxy during definition,
            # so they have no pre-existing attribute in self.saved.
            def original(value):
                if value is self.proxy:return time
                for old,new in self.replacements:
                    if value is new:return old
                return value
            def function(fn):
                if not isinstance(fn,types.FunctionType) or not self.selected(fn.__globals__):return
                if fn.__defaults__ is not None:fn.__defaults__=tuple(original(v) for v in fn.__defaults__)
                if fn.__kwdefaults__ is not None:fn.__kwdefaults__={k:original(v) for k,v in fn.__kwdefaults__.items()}
            for name,module in list(sys.modules.items()):
                if not isinstance(module,types.ModuleType) or not self.selected(vars(module)):continue
                for key,value in list(vars(module).items()):
                    replacement=original(value)
                    if replacement is not value:setattr(module,key,replacement)
                    if isinstance(value,types.FunctionType):function(value)
                    elif isinstance(value,type) and value.__module__==name:
                        for method in vars(value).values():
                            if isinstance(method,(classmethod,staticmethod)):method=method.__func__
                            if isinstance(method,property):
                                for fn in (method.fget,method.fset,method.fdel):function(fn)
                            else:function(method)


def cpp_reference_clock_header(original, output):
    """One clock-only substitution; all other bytes of the original stay exact."""
    original=Path(original);output=Path(output)
    old=b'std::chrono::duration<double>(\n            std::chrono::steady_clock::now().time_since_epoch()).count()'
    new=b'isolated_reference_transport::task_monotonic()'
    raw=original.read_bytes()
    if raw.count(old)!=1:raise ValueError('original reference clock expression changed')
    derived=raw.replace(old,new)
    if derived.replace(new,old)!=raw:raise ValueError('non-clock reference edit')
    destination=output/'task_clock_headers/alicia_d_driver/physical_reference_ros.hpp'
    destination.parent.mkdir(parents=True);destination.write_bytes(derived)
    write_new(output/'task_clock_header.json',dict(original=reference(original),derived=reference(destination),
        only_change='steady clock read -> actual physical task clock read',
        original_transaction_and_evidence_checks_unchanged=True,production_header_modified=False))
    return destination.parent.parent
