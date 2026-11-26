"""Serializable eight-reference commit. No stepping function and no hardware path."""
import json, math, threading, time
from pathlib import Path

import numpy as np
from frozen import HERE,PREP,digest,native_writer
from stop_owner import AXES,EightAxisOwner
from measurement_geometry import state_digest
from measurement_clearance import PairRoster

NATIVE_GUARD_NAMES=set('ABCDEFGHIJKLMNO')
class GuardFailure(RuntimeError):
    pass
def require(condition,message):
    if not condition:raise GuardFailure(message)
def eight(raw):
    arr=np.asarray(raw,dtype=float)
    require(arr.shape==(8,) and np.isfinite(arr).all(),'missing_or_nonfinite_eight_axis_sample')
    return arr
def inside(q,lo,hi):
    return bool(np.all(q>=lo) and np.all(q<=hi))

def verify_native_permission(identities,expected_receipt_digest,wall_start):
    """Digest is passed from the preregistered read-only isolated launcher, never from an incoming reference."""
    import os
    path=HERE/'admission/first_integration.json'
    require(path.is_file() and digest(path)==expected_receipt_digest,'no_bound_admission')
    permit=json.loads(path.read_bytes())
    require(permit.get('first_integration')=='PASS' and permit.get('scope')=='local_stop_bench_only','integration_blocked')
    rows=permit.get('matrix',[])
    require(len(rows)==15 and {x['id'] for x in rows}==NATIVE_GUARD_NAMES and all(x['status']=='PASS' for x in rows),'incomplete_gate_matrix')
    require(permit.get('trial_id')==identities['trial_id'] and all(permit.get('hashes',{}).get(k)==v for k,v in identities.items() if k!='trial_id'),'permit_identity_mismatch')
    require(permit.get('explicit_authorization') is True,'missing_trial_authorization')
    # An unqualified hand-written gate table cannot unlock the final native port.
    for key,rel in [('local_certificate','local_safe_domain/local_safe_domain_certificate.json'),
                    ('stop_certificate','reachable_sets/stop_reachable_set_certificate.json'),
                    ('path_certificate','bench_trajectory/bench_path_clearance_certificate.json')]:
        f=HERE/rel
        require(f.is_file() and permit.get('evidence_digests',{}).get(key)==digest(f),'missing_'+key)
        evidence=json.loads(f.read_bytes())
        qualification=evidence.get('nominal_continuous_reference') if key=='path_certificate' else evidence.get('status')
        require(qualification=='PASS','unqualified_'+key)
        if key=='local_certificate':
            require(evidence['model_sha256']==identities['model_hash'] and evidence['scene_sha256']==identities['scene_hash'],'domain_identity_mismatch')
    trajectory=HERE/'bench_trajectory/bench_path.npz'
    manifest=json.loads((HERE/'bench_trajectory/bench_path_manifest.json').read_bytes())
    require(digest(trajectory)==identities['path_hash']==manifest['files']['bench_path.npz'],'path_identity_mismatch')
    require(os.environ.get('INTEGRATED_SANDBOX')=='1' and os.readlink('/proc/self/ns/net')!=os.environ.get('INTEGRATED_HOST_NET_NS'),'non_private_namespace')
    status=Path('/proc/self/status').read_text()
    require('NoNewPrivs:\t1' in status and 'Seccomp:\t2' in status and not any(x.name.startswith(('ttyUSB','ttyACM','video','hidraw','dri','bus')) for x in Path('/dev').iterdir()),'isolation_lost')
    for p in [path,PREP/'models/stop_bench/model.xml']:
        require(os.statvfs(str(p)).f_flag & os.ST_RDONLY,'unfrozen_source_mount')
    require(type(permit.get('max_steps')) is int and permit['max_steps']>0 and math.isfinite(permit.get('wall_timeout_s',float('nan'))) and permit['wall_timeout_s']>0,'missing_budget')
    require(time.monotonic_ns()<=wall_start+permit['wall_timeout_s']*1e9,'deadline_elapsed')
    return permit

class SimulationSink:
    """Context owns a single simulation data block; sole original writer has no integration or ROS API."""
    _contexts={}
    _claim=threading.Lock()
    def __init__(self,mj,model,data,identities,permit_digest=None):
        require(type(model) is mj.MjModel and type(data) is mj.MjData and model.nu==8,'native_types')
        require(mj.__version__=='3.2.3' and model.nq==model.nv==model.nu==8 and model.opt.timestep==.002 and data.model is model,'wrong_model')
        require(identities['model_hash']==digest(PREP/'models/stop_bench/model.xml') and identities['scene_hash']==digest(PREP/'models/stop_bench/scene_contract.json'),'foreign_scene')
        xml=PREP/'models/stop_bench/model.xml'
        contract=json.loads((xml.parent/'scene_contract.json').read_bytes())
        for name,expected in contract['asset_sha256'].items():
            assets=list(xml.parent.rglob(name));require(len(assets)==1 and digest(assets[0])==expected,'mesh_hash_mismatch')
        def compiled_hash(m):
            import hashlib
            buf=np.empty(mj.mj_sizeModel(m),dtype='uint8')
            mj.mj_saveModel(m,None,buf)
            return hashlib.sha256(buf.tobytes()).hexdigest()
        self._compiled=compiled_hash
        self.compiled_hash=compiled_hash(mj.MjModel.from_xml_path(str(xml)))
        require(compiled_hash(model)==self.compiled_hash,'compiled_model_identity')
        self._writer=native_writer()
        self._mj,self._m,self._d=mj,model,data
        self._j=[mj.mj_name2id(model,mj.mjtObj.mjOBJ_JOINT,n) for n in AXES]
        self._a=[mj.mj_name2id(model,mj.mjtObj.mjOBJ_ACTUATOR,n+'_act') for n in AXES]
        require(sorted(self._a)==list(range(8)) and list(model.actuator_trnid[self._a,0])==self._j,'actuator_joint_mapping')
        self._ids=dict(identities);self._permit=permit_digest;self._start=time.monotonic_ns()
        self._qa=model.jnt_qposadr[self._j];self._va=model.jnt_dofadr[self._j]
        require(mj.get_mjcb_control() is None and model.nplugin==0,'other_control_source')
        # A granted native writer needs a matching full initial state and no other data owner.
        v=np.empty(mj.mj_stateSize(model,int(mj.mjtState.mjSTATE_INTEGRATION)));mj.mj_getState(model,data,v,int(mj.mjtState.mjSTATE_INTEGRATION))
        import hashlib
        require(hashlib.sha256(v.astype('<f8').tobytes()).hexdigest()==self._ids['source_state_hash'],'source_state_mismatch')
        with self._claim:
            require(id(data) not in self._contexts,'duplicate_MjData_writer')
            self._contexts[id(data)]=data
        self.native_commits=0
        self.__port=None;self.__cap=None;self.__written_step=None
    def _bind_port(self,port):
        with self._claim:
            require(self.__port is None and type(port) is Port and port._sink is self and port.ids==self._ids,'unbound_or_second_port')
            self.__port=port;self.__cap=object()
            return self.__cap
    def _validate_owner(self,capability):
        p=self.__port
        require(capability is not None and capability is self.__cap and p is not None and p._lock._is_owned(),'missing_control_owner_capability')
        require(p.reason is None and p._owner.events[-1]['state']!='FAULT','owner_fault')
        return p
    def bind_monitor_policy(self,limits):
        import hashlib
        policy={k:(v.tolist() if isinstance(v,np.ndarray) else v) for k,v in limits.items()}
        self._policy_hash=hashlib.sha256(json.dumps(policy,sort_keys=True,separators=(',',':'),allow_nan=False).encode()).hexdigest()
    def echo(self):return tuple(self._d.ctrl[self._a])
    def check(self,scope,step,*,observe_only=False):
        require(scope=='native' and self._permit,'no_native_permission')
        require(self._compiled(self._m)==self.compiled_hash,'native_model_changed')
        permit=verify_native_permission(self._ids,self._permit,self._start)
        require(permit.get('monitor_policy_sha256')==getattr(self,'_policy_hash',None),'monitor_policy_mismatch')
        within=step<=permit['max_steps'] if observe_only else step<permit['max_steps']
        require(within and abs(self._d.time-step*.002)<=1e-12,'step_or_budget_mismatch')
        return permit
    def _physics_step_at_authorized_boundary(self,step,*,capability=None):
        p=self._validate_owner(capability)
        require(p._last_fb_step==step and p._last_integrated_boundary+1==step,'unmatched_observation_or_duplicate_step')
        self.check('native',step)
        self._mj.mj_step(self._m,self._d)
    def emit(self,values,step,*,capability=None):
        p=self._validate_owner(capability)
        ev=p._owner.events[-1]
        require(p._stop is None and ev['event']=='advance' and ev['source_step']==step and tuple(values)==tuple(ev['q_reference8']) and self.__written_step!=step,'unmatched_or_replayed_owner_commit')
        self.check('native',step)
        arr=eight(values)
        model,data=self._m,self._d
        limits=model.actuator_ctrlrange[self._a]
        require(inside(arr,limits[:,0],limits[:,1]),'control_range')
        pq=data.qpos.copy();pv=data.qvel.copy()
        self._writer(None,model,data,self._j,self._a,arr)
        require(self.echo()==tuple(arr) and np.array_equal(pq,data.qpos) and np.array_equal(pv,data.qvel),'native_echo_or_state_mismatch')
        self.native_commits+=1;self.__written_step=step

class Port:
    """One outer lock fences STOP vs pending commits and commits vs native readback."""
    def __init__(self,owner,sink,identities,limits,clock,*,scope,wall_reader=time.monotonic_ns):
        require(isinstance(owner,EightAxisOwner) and scope in ('native','software'),'invalid_owner_or_scope')
        require((type(sink) is SimulationSink)==(scope=='native'),'wrong_sink_scope')
        self._owner,self._sink,self.ids=owner,sink,dict(identities)
        from types import MappingProxyType
        self.limits=MappingProxyType({k:(tuple(v) if isinstance(v,(np.ndarray,list)) else v) for k,v in limits.items()});self._lock=threading.RLock();self._ticket=None
        self.__sink_cap=sink._bind_port(self)
        self.scope=scope;self.wall=wall_reader;self.reason=None;self.journal=[];self._sample=None
        self._last=None;self._stop=None;self._last_fb_step=None;self._qual=None
        self._roster=PairRoster(PREP/"geometry/pair_roster.csv")
        self._published=threading.Event();self._last_integrated_boundary=-1;self._last_written=0;self._freeze_step=None
        if scope=='native':
            require(self.ids==sink._ids,'writer_identity_mismatch')
            self._sink.bind_monitor_policy(limits)
        require(self._sink.echo()==tuple(owner.events[-1]['q_reference8']),'initial_ctrl_reference_mismatch')
    def _record(self,status,reason,clock,**details):
        row=dict(**self.ids,status=status,reason=reason,source_step=clock.step,sim_ns=clock.sim_ns,wall_ns=clock.wall_ns,**details)
        self.journal.append(row);return row
    def _fault(self,message,clock):
        self.reason=message;self._ticket=None
        if self._owner.events[-1]['state']!='FAULT':
            # Use the original public invalid-feedback path to latch FAULT; preserve the concrete cause on this port.
            self._owner.observe(clock,self.ids,q=None,dq=None,reference_echo=None,valid=False)
        return self._record('BLOCKED',message,clock)
    def feedback(self,clock,identities,row):
        with self._lock:
            if self.reason:return self._record('BLOCKED',self.reason,clock)
            try:
                if self.scope=='native':
                    for name in ('qdd8','actuator_force8','generalized_actuator_force8','dq_reference8','q_error8'):eight(row[name])
                    vmax=eight(self.limits["certified_actual_speed_abs_max"])
                    amax=eight(self.limits["certified_actual_acceleration_abs_max"])
                    require(np.all(vmax>=0) and np.all(amax>=0) and np.all(np.abs(eight(row['dq_actual8']))<=vmax)
                            and np.all(np.abs(eight(row['qdd8']))<=amax),'velocity_or_acceleration_guard')
                require(dict(identities)==self.ids and all(row.get(k)==v for k,v in self.ids.items()),'measurement_identity_mismatch')
                q=eight(row['q_actual8']);dq=eight(row['dq_actual8']);echo=eight(row['ctrl8'])
                require(not self._last_fb_step==clock.step,'duplicate_feedback')
                require(row['source_step']==clock.step and row['sim_ns']==clock.sim_ns,'stale_feedback_step')
                require(0<=clock.wall_ns-row['sample_wall_ns']<=self.limits['feedback_age_ns'],'late_feedback')
                require(tuple(echo)==self._sink.echo(),'unexpected_CTRL_echo')
                require(inside(q,self.limits['lo'],self.limits['hi']),'actual_outside_local_domain')
                require(self._qualify(row,clock,q),'incomplete_dynamic_monitoring')
                e=self._owner.observe(clock,identities,q=q,dq=dq,reference_echo=echo)
                require(e['state']!='FAULT',e.get('reason','owner_fault'))
                self._sample=row;self._last_fb_step=clock.step
                return self._record(e['action'],'feedback',clock,state=e['state'])
            except (ValueError,KeyError,TypeError,GuardFailure) as ex:
                return self._fault(str(ex),clock)
    def _qualify(self,row,clock,q):
        c=row['clearance']
        expected=dict(model_hash=self.ids['model_hash'],scene_hash=self.ids['scene_hash'],q8_sha256=state_digest(q),source_step=clock.step)
        received=self._roster.summarize(row['pair_evidence'],expected)
        require(received is not None and all(received.get(k)==c.get(k) for k in ['count','pair','minimum_m','intersecting_pairs','full_coverage']),'FCL_summary_or_pair_count_mismatch')
        require(c['source_step']==clock.step and c['q8_sha256']==state_digest(q)
                and c['model_hash']==self.ids['model_hash'] and c['scene_hash']==self.ids['scene_hash']
                and c['required_set_sha256']==self.limits['roster_sha256'],'stale_or_foreign_FCL')
        require(c['full_coverage'] is True and c['count']==c['required_count']==85,'missing_FCL_pair')
        require(math.isfinite(c['minimum_m']) and c['minimum_m']>self.limits['clearance_floor_m']
                and not c['intersecting_pairs'],'minimum_clearance')
        # These margins must be derived by the frozen reachability proof, never from past test thresholds.
        low,hi=eight(self.limits['stop_excursion_lo']),eight(self.limits['stop_excursion_hi'])
        require((low>=0).all() and (hi>=0).all() and inside(q-low,self.limits['lo'],self.limits['hi'])
                and inside(q+hi,self.limits['lo'],self.limits['hi']),'stop_reachable_set_near_boundary')
        return True
    def prepare(self,clock):
        with self._lock:
            if self.reason or self._published.is_set() or self._ticket is not None:return None
            self._ticket=(object(),self._owner.lease(),clock.step)
            return self._ticket[0]
    def commit(self,ticket,clock,identities):
        with self._lock:
            if self.reason:return self._record('BLOCKED',self.reason,clock)
            if self._published.is_set():return self._record('STOP','latched_replay_rejected',clock)
            try:
                require(self._ticket is not None and ticket is self._ticket[0] and self._ticket[2]==clock.step,'wrong_pending_ticket')
                _,lease,_=self._ticket;self._ticket=None
                require(identities==self.ids,'identity_changed')
                require(self._last_fb_step==clock.step and self._sample is not None,'no_same_step_qualified_feedback')
                require(0<=self.wall()-self._sample['sample_wall_ns']<=self.limits['feedback_age_ns'],'stale_at_commit')
                self._sink.check(self.scope,clock.step)
                ev=self._owner.advance(lease,clock,identities)
                require(ev['event']=='advance','owner_advance_denied')
                require(inside(eight(ev['q_reference8']),self.limits['lo'],self.limits['hi']),'reference_out_of_domain')
                self._sink.emit(ev['q_reference8'],clock.step,capability=self.__sink_cap)
                require(self._sink.echo()==tuple(ev['q_reference8']),'write_echo_mismatch')
                self._last_written=clock.step
                return self._record('COMMITTED_'+self.scope.upper(),'eight_at_one_boundary',clock,target8=ev['q_reference8'])
            except Exception as ex:
                return self._fault(str(ex),clock)
    def stop(self,sid,clock,identities):
        self._published.set()  # visible without waiting on an in-flight owner transaction
        with self._lock:
            if self.reason:return self._record('BLOCKED',self.reason,clock)
            if self._stop:return self._record('STOP','already_latched',clock)
            self._ticket=None;self._stop=sid
            ev=self._owner.request_stop(sid,'all',clock,identities)
            if ev['event']!='stop_request':return self._fault(ev.get('reason','request_refused'),clock)
            ev=self._owner.accept_stop(sid,clock,identities,wall_reader=self.wall)
            if ev['event']!='reference_freeze' or self._sink.echo()!=tuple(ev['q_reference8']):
                return self._fault('freeze_readback_failed',clock)
            self._freeze_step=clock.step
            return self._record('STOP','frozen_eight_echo_verified',clock,reference=ev['q_reference8'])
    def watchdog(self,clock):
        with self._lock:
            e=self._owner.poll(clock,self.ids)
            return self._fault(e.get('reason','watchdog'),clock) if e['state']=='FAULT' else self._record(e['action'],'watchdog',clock)

    def one_interval(self,clock):
        """Sole step site; callable only after the same boundary was observed and its command committed.
        Software sinks implement the method on an inert counter to exercise race ordering.
        Frozen-reference observation intervals require their own preauthorized hold budget.
        """
        with self._lock:
            if self.reason:return self._record('BLOCKED',self.reason,clock)
            if self._published.is_set() and self._freeze_step is None:
                return self._record('STOP','request_published_step_withheld',clock)
            try:
                require(self._last_integrated_boundary+1==clock.step and self._last_fb_step==clock.step
                        and self._sample is not None,'unqualified_or_repeated_step')
                require(0<=self.wall()-self._sample['sample_wall_ns']<=self.limits['feedback_age_ns'],'stale_before_step')
                if self._freeze_step is None:
                    require(self._last_written==clock.step,'missing_reference_commit')
                else:
                    require(clock.step-self._freeze_step<self.limits['stop_and_hold_max_steps'],'hold_budget')
                    require(tuple(self._owner.events[-1]['q_reference8'])==self._sink.echo(),'frozen_echo_changed')
                self._sink.check(self.scope,clock.step)
                # A publication after this last test can race only with this single interval.
                if self._published.is_set() and self._freeze_step is None:
                    return self._record('STOP','request_published_step_withheld',clock)
                self._sink._physics_step_at_authorized_boundary(clock.step,capability=self.__sink_cap)
                self._last_integrated_boundary=clock.step
                return self._record('INTERVAL_CONSUMED','one_backend_interval',clock)
            except Exception as ex:return self._fault(str(ex),clock)
