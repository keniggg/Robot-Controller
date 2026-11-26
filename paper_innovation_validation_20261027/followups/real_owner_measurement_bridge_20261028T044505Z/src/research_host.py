"""Independent host for an already-existing, exclusively leased research owner.

The production CameraNode is never imported. Live data and offline fixtures use
the same bridge and writer; their provenance and authorization remain distinct.
"""
from pathlib import Path
import copy,json,threading,time
from bridge_contract import Permit,authorize_live,canonical,sha,ROOT
from owner_binding import OwnerBinding
from measurement_bridge import MeasurementBridge

class ResearchHost:
    def __init__(self,binding,permit,initial_gate,publishers,*,writer_fault=None):
        if not isinstance(permit,Permit):raise TypeError('checked live approval or explicit offline capability required')
        if binding.origin!=permit.origin:raise ValueError('binding provenance differs from permit')
        if not all(callable(v) for v in publishers.values()):raise ValueError('publication callbacks must be explicit')
        # Hooks and exclusive owner lease are installed transactionally before
        # SDK calls. No writer failure may silently leave a second owner active.
        self.binding=binding;self.permit=permit;self.publishers=dict(publishers);self.driver=None;self.driver_errors=[]
        self.bridge=MeasurementBridge(binding,permit,initial_gate=initial_gate,publication_components=list(publishers),writer_fault=writer_fault)
        try:binding.install(self.bridge)
        except BaseException:
            with self.bridge.lock:self.bridge._fault('owner_binding_failed');self.bridge._finish('FAILED')
            raise
    def observe_context(self,kind,message,**fields):
        return self.binding.safe('context',kind,message,**fields)
    def call_publisher(self,rid,component,callback,*args,**kwargs):
        safe=self.binding.safe;safe('publication_component',rid,component,'begin')
        try:
            result=callback(*args,**kwargs)
        except BaseException as exc:
            safe('publication_component',rid,component,'error',type(exc).__name__+': '+str(exc));raise
        else:safe('publication_component',rid,component,'complete');return result
    def publish_returned(self,rid,returned):
        if rid is None:return
        safe=self.binding.safe;safe('publication','publish_begin',read_id=rid)
        try:
            for name,callback in self.publishers.items():self.call_publisher(rid,name,callback,returned,self.bridge.pairs.get(rid))
        except BaseException:
            safe('publication','publish_failed',read_id=rid);raise
        else:safe('publication','publish_complete',read_id=rid)
    def read_once(self):
        """One original SDK owner read, exact returned object/exception preserved.
        Publication is a separate call and cannot overwrite a read outcome.
        """
        before=self.bridge.journal.sequence
        value=self.binding.read()
        rid=(self.bridge.journal.instance+':'+str(before)) if self.bridge.journal.sequence>before else None
        return rid,value
    def start_driver(self):
        """Optional single owner thread, after actual binding/authorization only.
        It never constructs/restarts/stops a device or retries a source error.
        """
        if self.driver is not None:raise ValueError('only one owner driver per host')
        def drive():
            try:
                self.binding.safe('boundary_readback','start')
                while not self.bridge.finished.is_set() and self.bridge.cutoff is None:
                    rid,value=self.read_once()
                    if rid is not None and self.bridge.results.get(rid,{}).get('outcome')=='complete':self.publish_returned(rid,value)
            except BaseException as exc:
                self.driver_errors.append(dict(type=type(exc).__name__,error=str(exc)))
                self.binding.safe('observation_failed','independent_owner_driver',repr(exc))
            finally:
                # Never reset owner or send any stop/brake command. The watchdog
                # and postflight deal with partial traces and late callbacks.
                if not self.bridge.finished.is_set():self.binding.safe('boundary_readback','end')
                self.binding.safe('owner_interval_done')
                if self.bridge.finished.is_set():self.binding.detach()
        self.driver=threading.Thread(target=drive,name='single-existing-sdk-owner',daemon=True);self.driver.start()
    def wait(self,timeout=None):return self.bridge.wait(timeout)
    def finish_owner_interval(self,readback=True):
        if readback:self.binding.safe('boundary_readback','end')
        self.binding.safe('owner_interval_done')
    def save_control_result(self):
        """Separate from watchdog/drain; no successful seal is written here."""
        result=self.bridge.wait(0)
        if result is None:raise ValueError('measurement has not reached a terminal state')
        result['driver_errors']=copy.deepcopy(self.driver_errors)
        result['driver_stopped']=self.driver is None or not self.driver.is_alive()
        result['actual_writer_status_at_receipt']=self.bridge.writer.snapshot()
        root=Path(self.permit.output)
        with (root/'control/CONTROL_RESULT.json').open('xb') as f:f.write(canonical(result))
        return result

def bind_live(owner,configuration,config,approval,*,process_instance,initial_gate,publishers):
    """Usable real-data branch: consumes an actual owner and external approval.

    No future TF window, measured latency budget, or UNKNOWN research threshold
    is used to reject the first authorized finite measurement.
    """
    permit=authorize_live(config,approval)
    binding=OwnerBinding(owner,configuration,'independent_research_owner',process_instance,'live_observer')
    expected=config.get('owner_code',{})
    if not expected:raise ValueError('actual independent owner code pins required')
    for row in binding.identity['loaded_sources']:
        p=Path(row['path'])
        if ROOT.parents[1] not in p.parents:raise ValueError('formal/outside owner source cannot be used by research host')
        pinned=expected.get(row['method'],{})
        if any(pinned.get(k)!=row[k] for k in ('disk_sha256','loaded_code_sha256')):raise ValueError('actual loaded owner method differs: '+row['method'])
    profile=binding.identity['runtime_profile'];mode=profile.get('mode_depth_preset',{})
    if (mode.get('mode'),mode.get('preset'))!=('unknown','high_accuracy'):raise ValueError('actual mode/preset differs; no switch performed')
    if not configuration.get('geometry_activation_stamp_ns'):raise ValueError('actual geometry activation identity required')
    return ResearchHost(binding,permit,initial_gate,publishers)
