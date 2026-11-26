"""Explicit synthetic owner, packets and timing; never a physical SDK owner."""
import copy,json,os,threading,time
from contextlib import contextmanager
from pathlib import Path
from types import SimpleNamespace
from fixtures import fixture
from owner_binding import OwnerBinding
from bridge_contract import Limits,offline_test_permit
from research_host import ResearchHost
class FixtureError(RuntimeError):pass
class Frame:
    def __init__(self,a):self.a=a
    def get_data(self):return self.a
class Frames:
    def __init__(self,e):self.e=e
    def get_color_frame(self):return Frame(self.e['arrays']['color_native'])
    def get_depth_frame(self):return Frame(self.e['arrays']['depth_native'])
class Advanced:
    def __init__(self):self.reads=0;self.block=None
    def serialize_json(self):
        self.reads+=1
        if self.block:self.block.wait()
        return '{"parameters":{"fixture":"SYNTHETIC"}}'
class FixtureOwner:
    _synthetic_fixture=True
    def __init__(self,fail=None,release=None):
        self.env=fixture();self.pipeline=object();self.rs=object();self.simulate=False;self.capture_upstream_enabled=True
        self._passive_observer=None;self._stationary_history_epoch=3;self.last_read_diagnostics=None;self.last_upstream_pair=None
        self.runtime_profile=copy.deepcopy(self.env['upstream_metadata']['profile']);self.mode_depth_preset=SimpleNamespace(mode='unknown',advanced=Advanced(),baseline='{"parameters":{"fixture":"SYNTHETIC_baseline"}}')
        self.read_calls=0;self.provider_calls=0;self.fail=fail;self.error=FixtureError('SYNTHETIC original owner error');self.release=release;self.entered=threading.Event();self.returned=None;self.gate=True
    @contextmanager
    def _read_stage(self,diagnostic,name):
        try:yield
        except BaseException:diagnostic['failed_stage']=name;raise
    def _raw_frame_diagnostics(self,frames):return copy.deepcopy(self.env['upstream_metadata']['device_frames'])
    def _reset_stationary_history(self,reason='history_reset'):self._stationary_history_epoch+=1
    def _stationary_history_owner(self):return ('SYNTHETIC_history',self._stationary_history_epoch)
    def _provider(self):self.provider_calls+=1;return self.gate
    def read(self):
        self.read_calls+=1;self.env=fixture(self.read_calls-1);self.runtime_profile=copy.deepcopy(self.env['upstream_metadata']['profile']);d={'result':'error'};self.last_read_diagnostics=d
        try:
            with self._read_stage(d,'wait_for_frames'):
                self.entered.set()
                if self.release:self.release.wait()
                if self.fail=='wait':raise self.error
            frames=Frames(self.env)
            with self._read_stage(d,'raw_frame_diagnostics'):d['raw_frames']=self._raw_frame_diagnostics(frames)
            with self._read_stage(d,'depth_filter_0_spatial'):
                if self.fail=='filter':raise self.error
            with self._read_stage(d,'stationary_evidence'):active=self._provider()
            callback=getattr(self,'_passive_encoder_evidence',None)
            if callback:callback(active)
            self.last_upstream_pair=dict(arrays={k:v for k,v in self.env['arrays'].items() if k not in ('rgb','depth_processed')},metadata=copy.deepcopy(self.env['upstream_metadata']))
            self.returned=(self.env['arrays']['rgb'],self.env['arrays']['depth_processed']);d['result']='complete'
            if self.fail=='after_complete':raise self.error
            return self.returned
        finally:
            if self.fail=='cleanup':self._reset_stationary_history('SYNTHETIC cleanup');raise self.error
def make_host(base,*,owner=None,n=2,admission=2.,inflight=.4,drain=5.,queue_items=128,queue_bytes=64*1024*1024,event_bytes=24*1024*1024,writer_fault=None):
    base=Path(base);base.mkdir(parents=True,exist_ok=True);owner=owner or FixtureOwner()
    cfg={'geometry_activation_stamp_ns':'SYNTHETIC_activation','async_publication_enabled':True}
    binding=OwnerBinding(owner,cfg,'independent_research_owner','SYNTHETIC_process','synthetic_fixture')
    limits=Limits(n,admission,inflight,drain,queue_items,queue_bytes,event_bytes)
    permit=offline_test_permit(binding.identity['camera_owner_id'],cfg,base/'session',limits)
    pubs={k:(lambda value,meta:None) for k in ('rgb','depth_processed','aux')}
    gate=dict(value=True,owner_token=permit.owner_token,observed_monotonic=time.monotonic(),source='existing_gate_single_evaluation')
    host=ResearchHost(binding,permit,gate,pubs,writer_fault=writer_fault)
    return host
def settle(host,timeout=8.):
    result=host.wait(timeout)
    if result is None:
        host.bridge.stop_recording('SYNTHETIC test cleanup');result=host.wait(2)
    if result is None:raise AssertionError('watchdog did not terminate')
    host.bridge.writer.thread.join(1.)
    host.bridge.writer.process.wait(timeout=1.)
    p=Path(host.permit.output)/'control/CONTROL_RESULT.json'
    if not p.exists():host.save_control_result()
    return result
def run_success(base,n=2):
    h=make_host(base,n=n);h.start_driver();r=settle(h);return h,r
