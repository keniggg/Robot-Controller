"""A concrete adapter for an existing independent RealSenseManager instance.

No constructor/start/stop/setter/second read/temperature query is called.
Hooks are restored only after its admitted read has left the owner thread.
"""
from contextlib import contextmanager
from pathlib import Path
import copy,hashlib,inspect,json,marshal,os,threading,time,types
from bridge_contract import canonical,sha,ROOT
_REGISTRY={};_LOCK=threading.RLock()
REQUIRED=('read','_read_stage','_raw_frame_diagnostics','_reset_stationary_history','_stationary_history_owner')
def actual_identity(owner,configuration,process_instance):
    pipeline=getattr(owner,'pipeline',None)
    token=sha(canonical([os.getpid(),process_instance,id(owner),id(pipeline),id(getattr(owner,'rs',None))]))
    source=[]
    # Instance wrappers are installed after this snapshot; inspect original class.
    for name in REQUIRED:
        fn=getattr(owner,name,None)
        code=getattr(fn,'__code__',None)
        if code is None:raise ValueError('uninspectable required owner method: '+name)
        p=Path(code.co_filename).resolve()
        source.append(dict(method=name,path=str(p),disk_sha256=sha(p.read_bytes()),loaded_code_sha256=sha(marshal.dumps(code))))
    return dict(camera_owner_id=token,process_instance=process_instance,pid=os.getpid(),pipeline_identity=id(pipeline),
        sdk_owner_identity=id(getattr(owner,'rs',None)),simulate=getattr(owner,'simulate',None),
        history_epoch=getattr(owner,'_stationary_history_epoch',None),configuration_sha256=sha(canonical(configuration)),
        configured_values=copy.deepcopy(configuration),runtime_profile=copy.deepcopy(getattr(owner,'runtime_profile',{})),loaded_sources=source)
def stable_configuration(profile):
    p=copy.deepcopy(profile);p.pop('stationary_temporal',None)
    return p
class OwnerBinding:
    def __init__(self,owner,configuration,scope,process_instance,origin):
        if scope!='independent_research_owner':raise ValueError('formal production owner is forbidden')
        if any(not callable(getattr(owner,n,None)) for n in REQUIRED):raise ValueError('owner missing required observation interfaces')
        if getattr(owner,'pipeline',None) is None:raise ValueError('already owned SDK pipeline required; bridge never starts one')
        if origin=='live_observer' and (getattr(owner,'simulate',None) is not False or getattr(owner,'_synthetic_fixture',False)):
            raise ValueError('synthetic owner cannot be relabeled real')
        if getattr(owner,'capture_upstream_enabled',None) is not True:raise ValueError('owner upstream capture must already be enabled; bridge will not reconfigure')
        if getattr(owner,'_passive_observer',None) is not None:raise ValueError('existing observer ownership conflict')
        self.owner=owner;self.configuration=copy.deepcopy(configuration);self.origin=origin;self.scope=scope
        self.identity=actual_identity(owner,configuration,process_instance);self.saved={};self.regional=[];self.bridge=None;self.installed=False
        self.pipeline=owner.pipeline;self.sdk=getattr(owner,'rs',None);self.profile=stable_configuration(self.identity['runtime_profile'])
        self.thread_id=None;self.registry_key=(os.getpid(),id(owner.pipeline))
    def snapshot(self):
        o=self.owner
        token=o._stationary_history_owner()
        return dict(camera_owner_id=self.identity['camera_owner_id'],history_epoch=getattr(o,'_stationary_history_epoch',None),
            history_owner_token=sha(canonical(token)) if token is not None else None,
            runtime_profile=copy.deepcopy(getattr(o,'runtime_profile',{})),configuration_sha256=sha(canonical(self.configuration)))
    def unchanged(self):
        o=self.owner
        return o.pipeline is self.pipeline and getattr(o,'rs',None) is self.sdk and stable_configuration(getattr(o,'runtime_profile',{}))==self.profile and sha(canonical(self.configuration))==self.identity['configuration_sha256']
    def _save_set(self,obj,name,value,store):
        store.append((obj,name,name in obj.__dict__,obj.__dict__.get(name)));setattr(obj,name,value)
    def install(self,bridge):
        with _LOCK:
            if self.registry_key in _REGISTRY:raise ValueError('one recorder per existing pipeline')
            _REGISTRY[self.registry_key]=self
        self.bridge=bridge;self.changes=[]
        o=self.owner
        original_stage=o._read_stage;original_raw=o._raw_frame_diagnostics;original_reset=o._reset_stationary_history
        original_gate=getattr(o,'_passive_encoder_evidence',None)
        def safe(method,*args,**kwargs):
            try:return getattr(bridge,method)(*args,**kwargs)
            except BaseException as exc:
                try:bridge.observation_failed(method,type(exc).__name__+': '+str(exc))
                except BaseException:pass
                return None
        self.safe=safe
        @contextmanager
        def stage(this,diagnostic,name):
            rid=bridge.current_read
            if name=='regional_stationary_depth':
                try:self.bind_regional(rid)
                except BaseException as exc:safe('observation_failed','regional_bind',repr(exc))
            safe('stage',rid,name,'enter')
            try:
                with original_stage(diagnostic,name):yield
            except BaseException as exc:
                safe('stage',rid,name,'error',type(exc).__name__+': '+str(exc),id(exc));raise
            else:safe('stage',rid,name,'complete')
        def raw(this,frames):
            value=None
            try:value=original_raw(frames);return value
            finally:safe('raw_frames',bridge.current_read,frames,value)
        def reset(this,*args,**kwargs):
            before=getattr(o,'_stationary_history_epoch',None)
            try:return original_reset(*args,**kwargs)
            finally:safe('history_reset',bridge.current_read,before,getattr(o,'_stationary_history_epoch',None),kwargs.get('reason',args[0] if args else 'history_reset'))
        def gate(this,active):
            # Observe the result computed once by the unchanged owner provider.
            try:
                if original_gate:return original_gate(active)
            finally:safe('encoder_evidence',bridge.current_read,active)
        try:
            for name,fn in [('_read_stage',stage),('_raw_frame_diagnostics',raw),('_reset_stationary_history',reset),('_passive_encoder_evidence',gate)]:
                self._save_set(o,name,types.MethodType(fn,o),self.changes)
            self.installed=True
        except BaseException:
            self.detach();raise
    def bind_regional(self,rid):
        region=getattr(self.owner,'_regional_stationary',None)
        if region is None or not callable(getattr(region,'_passive_process',None)):
            raise ValueError('regional owner lacks per-filter phase interface')
        if all(x[0] is not region for x in self.regional):
            if getattr(region,'_passive_observer',None) is not None:raise ValueError('regional observer ownership conflict')
            self._save_set(region,'_passive_observer',self.bridge,self.regional)
            self._save_set(region,'_passive_read_id',rid,self.regional)
        else:region._passive_read_id=rid
    def read(self):
        # Recording is passive: return the exact original object, or re-raise
        # the exact original exception, even when any observer callback fails.
        if self.thread_id is None:self.thread_id=threading.get_ident()
        if self.thread_id!=threading.get_ident():raise RuntimeError('SDK owner read thread changed')
        rid=self.safe('begin_read');result=None;error=None
        try:
            result=self.owner.read();return result
        except BaseException as exc:error=exc;raise
        finally:
            self.safe('end_read',rid,getattr(self.owner,'last_read_diagnostics',None),error,result)
    def detach(self):
        # Never change hooks while a read is executing. Retain lease on timeout.
        if self.bridge is not None and (self.bridge.current_read is not None or self.bridge.owner_operation is not None):return False
        for obj,name,existed,value in reversed(getattr(self,'changes',[])+self.regional):
            if existed:setattr(obj,name,value)
            else:obj.__dict__.pop(name,None)
        with _LOCK:
            if _REGISTRY.get(self.registry_key) is self:_REGISTRY.pop(self.registry_key)
        self.installed=False;return True
