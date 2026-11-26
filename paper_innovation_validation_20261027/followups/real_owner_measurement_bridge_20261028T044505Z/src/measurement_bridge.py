"""Real-data event bridge and independent recording lifecycle.
No SDK/ROS constructor, no gate reevaluation, no movement or braking commands.
"""
import copy,json,threading,time,uuid
import numpy as np
from bridge_contract import canonical,sha
from passive_phases import PhaseJournal
from wire_packet import freeze
from async_writer import AsyncWriter
from owner_descriptor import descriptor
from evidence import owner_evidence
from frames import prepare

TERMINALS={'publish_complete','publish_failed','publication_not_due','replaced_pending','dropped_expired','dropped_future','dropped_invalid_clock','dropped_on_failure','dropped_on_close','dropped_discarded','rejected_after_failure','rejected_after_close','rejected_busy','rejected_generation_change'}
class MeasurementBridge:
    def __init__(self,binding,permit,*,initial_gate,publication_components,writer_factory=AsyncWriter,writer_fault=None,clock=time.monotonic):
        permit.verify()
        if binding.identity['camera_owner_id']!=permit.owner_token or binding.identity['configuration_sha256']!=permit.configuration_sha256:
            raise ValueError('actual owner/configuration differs from authorized binding')
        now=clock()
        if (initial_gate.get('value') is not True or initial_gate.get('owner_token')!=permit.owner_token or
                initial_gate.get('source')!='existing_gate_single_evaluation' or
                not 0<=now-initial_gate.get('observed_monotonic',float('-inf'))<=.25):
            raise ValueError('original single-evaluation gate unknown/unqualified/stale (inherited .25 s)')
        if not publication_components or len(set(publication_components))!=len(publication_components):raise ValueError('explicit publication component contract required')
        self.binding=binding;self.permit=permit;self.kind=permit.origin;self.clock=clock;self.lock=threading.RLock()
        self.current_read=None;self.owner_operation=None;self._admitting=False;self.gate_reads={};self.results={};self.native={};self.pairs={};self.publication_terminal={};self.publication_started=set();self.components={};self.component_contract=tuple(publication_components)
        self.started=now;self.admission_deadline=now+permit.limits.admission_sec;self.cutoff=None;self.inflight_deadline=None;self.drain_deadline=None
        self.state='MEASURING';self.failures=[];self.cutoff_reason=None;self.last_gate=copy.deepcopy(initial_gate)
        self.finished=threading.Event();self.wake=threading.Event();self.context_count={};self.context_sequence=0;self.late_events=0;self.command_baseline=None
        self.input_closed=False;self.owner_interval_finished=False;self.observation_cutoff=None;self.final_result=None;self.initial_epoch=getattr(binding.owner,'_stationary_history_epoch',None)
        self.identity=copy.deepcopy(binding.identity)
        self.writer=writer_factory(permit.output,permit.origin,permit.limits,fault=writer_fault)
        self.journal=PhaseJournal(self.kind,permit.owner_token+':'+uuid.uuid4().hex,self._emit)
        self.trace_times=[]
        self._emit(dict(event='measurement_start',source_kind=self.kind,identity=self.identity,limits=permit.limits.__dict__,initial_gate=initial_gate,
            authorization_id=permit.authorization_id,initial_filter_history='unknown',production_thresholds_changed=False))
        self._watcher=threading.Thread(target=self._watch,name='measurement-cutoff-watchdog',daemon=True);self._watcher.start()
    def _emit(self,event,arrays=None,blobs=None):
        if self.finished.is_set() or self.input_closed:self.late_events+=1;return False
        row=dict(event,source_kind=self.kind,clock_domain='host_monotonic',clock_epoch=self.permit.clock_epoch)
        row.setdefault('monotonic_sec',self.clock())
        if row.get('event') in ('source_begin','source_stage','source_end','source_complete_pair'):self.trace_times.append(row['monotonic_sec'])
        try:packet=freeze(row,arrays,blobs,maximum=self.permit.limits.event_bytes);accepted=self.writer.submit(packet)
        except BaseException as exc:self.observation_failed('freeze_or_submit',repr(exc));return False
        if not accepted:self._fault('observer_queue_or_byte_loss')
        return accepted
    def _fault(self,reason):
        if reason not in self.failures:self.failures.append(reason)
        self._cutoff('fault:'+reason)
    def _cutoff(self,reason):
        if self.cutoff is None:
            self.cutoff=self.clock();self.cutoff_reason=reason;self.state='INFLIGHT_FINISH'
            self.inflight_deadline=self.cutoff+self.permit.limits.inflight_sec
        if self.current_read is None and self.owner_operation is None and not self._admitting and self.drain_deadline is None:
            self.drain_deadline=self.clock()+self.permit.limits.drain_sec;self.state='DRAINING'
        self.wake.set()
    def observation_failed(self,method,error):
        with self.lock:
            if self.finished.is_set():self.late_events+=1;return
            if self.current_read in self.journal.reads:self.journal.reads[self.current_read]['trace_complete']=False
            self._fault('bridge:'+method+':'+str(error))
    def begin_read(self):
        with self.lock:
            now=self.clock()
            if self.finished.is_set() or self.cutoff is not None:return None
            if now>=self.admission_deadline:self._cutoff('duration_limit');return None
            if self.current_read is not None:self._fault('overlapping_owner_read');return None
            if not self.binding.unchanged():self._fault('owner_or_configuration_changed');return None
            if self.journal.counts['source_started']>=self.permit.limits.source_read_attempts:self._cutoff('source_budget');return None
            self._admitting=True
            try:rid=self.journal.begin(self.binding.snapshot());self.current_read=rid
            finally:self._admitting=False
            if self.journal.counts['source_started']==self.permit.limits.source_read_attempts:self._cutoff('source_budget')
            return rid
    def stage(self,rid,name,action,error=None,error_identity=None):
        with self.lock:
            if rid is None:return
            if self.finished.is_set():self.late_events+=1;return
            if rid!=self.current_read:raise ValueError('stage not current owner read')
            self.journal.stage(rid,name,action,error,error_identity)
    def encoder_evidence(self,rid,active):
        with self.lock:
            self.last_gate=dict(value=bool(active),owner_token=self.permit.owner_token,observed_monotonic=self.clock(),source='existing_gate_single_evaluation')
            if rid is not None and not self.finished.is_set():
                self.gate_reads[rid]=self.gate_reads.get(rid,0)+1
                if self.gate_reads[rid]!=1:self._fault('gate_result_not_single_evaluation')
                self.journal.event('encoder_qualification',rid,**self.last_gate)
                if active is not True:self._fault('original_stationary_qualification_lost')
    def raw_frames(self,rid,frames,device_frames):
        with self.lock:
            if rid is None or self.finished.is_set():return
            arrays={};unknown=[]
            for name,getter in [('color_native','get_color_frame'),('depth_native','get_depth_frame')]:
                try:
                    frame=getattr(frames,getter)()
                    if not frame:raise ValueError('SDK plane absent')
                    a=np.asanyarray(frame.get_data());arrays[name]=np.frombuffer(a.tobytes(),dtype=a.dtype).reshape(a.shape)
                except BaseException as exc:unknown.append(dict(plane=name,reason=repr(exc)))
            ids=copy.deepcopy(device_frames)
            self.native[rid]=dict(ids=ids,hashes={n:sha(a.tobytes()) for n,a in arrays.items()})
            self._emit(dict(event='source_native_input',read_id=rid,device_frames=ids,unknown_planes=unknown),arrays)
    def history_reset(self,rid,before,after,reason):
        with self.lock:
            if rid is not None and not self.finished.is_set():
                self.journal.reset(rid,before,after,reason);self._fault('observed_history_reset')
    def regional_reset(self,rid):
        with self.lock:
            if rid is not None and not self.finished.is_set():
                self.journal.event('regional_history_reset',rid,reason='actual original reset call');self._fault('observed_regional_reset')
    def end_read(self,rid,diagnostic,error,returned):
        with self.lock:
            if rid is None:return
            if self.finished.is_set():self.current_read=None;self.binding.detach();return
            if rid!=self.current_read:raise ValueError('read end identity differs')
            result=self.journal.finish(rid,diagnostic or {},error,self.binding.snapshot());self.results[rid]=result
            # Keep current_read until same-read snapshots have been detached.
            try:
                if result['outcome']=='complete':
                    if self.gate_reads.get(rid)!=1:self._fault('original_gate_result_missing')
                    self._complete_pair(rid,returned)
                else:self._fault('source_'+result['outcome'])
                if not self.binding.unchanged() or getattr(self.binding.owner,'_stationary_history_epoch',None)!=self.initial_epoch:self._fault('owner_configuration_or_epoch_changed')
            except BaseException as exc:self._fault('source_pair_evidence:'+repr(exc))
            finally:
                self.current_read=None
                if self.cutoff is not None:self._cutoff(self.cutoff_reason)
                self.wake.set()
    def _complete_pair(self,rid,returned):
        if not isinstance(returned,tuple) or len(returned)!=2:raise ValueError('original pair return shape invalid')
        color,depth=returned;owner=self.binding.owner;payload=getattr(owner,'last_upstream_pair',None)
        if payload is None:raise ValueError('same-read upstream six-plane input absent')
        meta=descriptor(payload,color,depth,time.time_ns(),self.binding.configuration['geometry_activation_stamp_ns'])
        meta['timestamp_meaning']='host wall read completion, not ROS or calibrated exposure time'
        if self.kind=='synthetic_fixture':meta['synthetic_fixture']=True
        if self.kind=='live_observer' and meta.get('synthetic_fixture'):raise ValueError('synthetic input cannot be promoted')
        arrays=dict(payload['arrays'],rgb=color,depth_processed=depth)
        native=self.native.get(rid)
        if not native or set(native['hashes'])!={'color_native','depth_native'} or native['ids']!=meta['device_frames']:raise ValueError('SDK raw evidence not bound to same read')
        for n,h in native['hashes'].items():
            if n not in arrays or sha(arrays[n].tobytes())!=h:raise ValueError('raw plane differs from same-read pair')
        ev=owner_evidence(meta,self.kind,owner_id=self.permit.owner_token,epoch=self.initial_epoch,configuration=self.identity,initial_history_state=None)
        ev.update(source_read_id=rid,phase_result=self.results[rid],advanced_parameters_reference=getattr(self,'advanced_reference',None))
        env=dict(source_kind=self.kind,upstream_metadata=meta,owner_evidence=ev,configured_values=self.binding.configuration,source_provenance=dict(read_id=rid,owner_id=self.permit.owner_token,scope='actual supplied owner read; no replay'))
        prepare(dict(env,arrays=arrays))
        self.pairs[rid]=dict(capture_id=meta['capture_id'],source_stamp_ns=meta['source_stamp_ns'])
        self._emit(dict(event='source_complete_pair',read_id=rid,envelope=env,capture_id=meta['capture_id']),arrays)
    def boundary_readback(self,boundary='start'):
        """Called by the owner thread only after authorization; no get_option/setter."""
        with self.lock:
            if self.finished.is_set():return
            self.owner_operation='advanced_boundary_'+boundary
        owner=self.binding.owner;record=dict(event='advanced_readback',boundary=boundary,status='unknown',owner_id=self.permit.owner_token,history_epoch=getattr(owner,'_stationary_history_epoch',None),scope='boundary_only_not_fresh_per_frame')
        blobs={}
        try:
            text=owner.mode_depth_preset.advanced.serialize_json();raw=text.encode();obj=json.loads(raw)
            if not isinstance(obj.get('parameters'),dict):raise ValueError('parameters missing')
            blobs['advanced.original.json']=raw;record.update(status='recorded',raw_sha256=sha(raw))
        except BaseException as exc:record['reason']=repr(exc)
        with self.lock:
            self.owner_operation=None
            if self.finished.is_set():self.binding.detach();return
            self.advanced_reference=copy.deepcopy(record);self._emit(record,blobs=blobs)
            baseline=getattr(getattr(owner,'mode_depth_preset',None),'baseline',None)
            if isinstance(baseline,str):self._emit(dict(event='loaded_preset_baseline',representation='existing in-memory exact string'),blobs={'preset.loaded.json':baseline.encode()})
    def publication_component(self,rid,component,action,error=None):
        with self.lock:
            if rid is None or self.finished.is_set():return
            if component not in self.component_contract or action not in ('begin','complete','error'):raise ValueError('undeclared publication component/action')
            states=self.components.setdefault(rid,{})
            previous=states.get(component)
            if (action=='begin' and previous is not None) or (action!='begin' and previous!='begin'):
                self._fault('publication_component_sequence');return
            states[component]=action;key='publication_'+component+'_'+action
            self.journal.counts[key]=self.journal.counts.get(key,0)+1
            self.journal.event('publication_component',rid,component=component,action=action,error=error,meaning='publish API only, not transport or disk acknowledgement')
            if action=='error':self._fault('publication_component_error')
    def publication(self,event,snapshot=None,read_id=None,**fields):
        with self.lock:
            rid=read_id
            if snapshot is not None:
                upstream=getattr(snapshot,'upstream',None) or {}
                rid=getattr(snapshot,'passive_read_id',None) or upstream.get('metadata',{}).get('_passive_read_id') or rid
            if rid is None or self.finished.is_set():return
            if rid not in self.results or self.results[rid]['outcome']!='complete':raise ValueError('publication is not complete source')
            if rid in self.publication_terminal:
                self.journal.event('publication_protocol_error',rid,original_event=event,reason='duplicate_terminal')
                self._fault('duplicate_publication_terminal');return
            if event!='publish_begin' and event not in TERMINALS:raise ValueError('unknown publication event')
            if event=='publish_begin':
                if rid in self.publication_started:self._fault('duplicate_publication_begin')
                self.publication_started.add(rid)
            elif event in ('publish_complete','publish_failed') and rid not in self.publication_started:
                self._fault('publication_terminal_without_begin')
            self.journal.publication(event,rid,**fields)
            if event in TERMINALS:
                self.publication_terminal[rid]=event
                if event!='publish_complete':self._fault('publication_'+event)
                elif any(self.components.get(rid,{}).get(n)!='complete' for n in self.component_contract):self._fault('publication_components_missing')
            self.wake.set()
    def context(self,kind,message,*,publisher=None,received_monotonic=None):
        """Actual ROS message object or already serialized envelope; no subscriptions."""
        import io
        with self.lock:
            if self.finished.is_set() or self.input_closed:self.late_events+=1;return
            if kind not in ('sdk_command','accepted_feedback','tf','tf_static'):raise ValueError('unknown context type')
            now=self.clock() if received_monotonic is None else received_monotonic
            self.context_sequence+=1;self.context_count[kind]=self.context_count.get(kind,0)+1
            if isinstance(message,dict):
                raw=message['raw'];definition=message['definition'];mtype=message['message_type'];md5=message['md5'];header=message.get('header');values=message.get('values');publisher=publisher or message.get('publisher');connection_header=message.get('connection_header',{})
            else:
                b=io.BytesIO();message.serialize(b);raw=b.getvalue();definition=getattr(message,'_full_text',None);mtype=getattr(message,'_type',None);md5=getattr(message,'_md5sum',None)
                h=getattr(message,'header',None);header=None if h is None else dict(seq=getattr(h,'seq',None),frame_id=getattr(h,'frame_id',None),stamp_ns=h.stamp.to_nsec())
                publisher=publisher or (getattr(message,'_connection_header',None) or {}).get('callerid')
                connection_header=copy.deepcopy(getattr(message,'_connection_header',None) or {})
                values=dict(names=list(message.name),positions=list(message.position)) if kind in ('sdk_command','accepted_feedback') else None
            if kind=='sdk_command' and values:
                current=canonical(values)
                if self.command_baseline is None:self.command_baseline=current
                elif current!=self.command_baseline:self._fault('continuous_command_changed')
            blobs={kind+'.rosmsg':raw}
            if isinstance(definition,str):blobs[kind+'.definition.msg']=definition.encode()
            self._emit(dict(event='context',kind=kind,sequence=self.context_sequence,received_monotonic=now,source_header=header,message_type=mtype,md5sum=md5,publisher=publisher,connection_header=connection_header,values=values,raw_sha256=sha(raw),definition_sha256=sha(definition.encode()) if isinstance(definition,str) else None),blobs=blobs)
    def stop_recording(self,reason='operator_stop'):
        with self.lock:self._cutoff(reason)
    def owner_interval_done(self):
        with self.lock:self.owner_interval_finished=True;self.wake.set()
    def _watch(self):
        while not self.finished.is_set():
            self.wake.wait(.01);self.wake.clear()
            try:
                with self.lock:self._tick()
            except BaseException as exc:
                with self.lock:self._fault('watchdog:'+repr(exc));self._finish('FAILED')
    def _tick(self):
        now=self.clock();w=self.writer.snapshot()
        if w['writer_errors'] or w['writer_event_errors'] or w['observer_dropped']:self._fault('writer_or_observer_failure')
        if self.cutoff is None and now>=self.admission_deadline:self._cutoff('duration_limit')
        if self.cutoff is None:return
        if self.current_read is not None or self.owner_operation is not None:
            deadline=self.drain_deadline if self.drain_deadline is not None and self.current_read is None else self.inflight_deadline
            if now>=deadline:self._fault('inflight_timeout' if self.current_read is not None or self.drain_deadline is None else 'drain_owner_operation_timeout');self._finish('FAILED')
            return
        if self.drain_deadline is None:self._cutoff(self.cutoff_reason)
        complete={rid for rid,r in self.results.items() if r['outcome']=='complete'}
        outstanding=complete-set(self.publication_terminal)
        if not outstanding and self.owner_interval_finished and not self.input_closed:
            self._emit(dict(event='source_admission_closed',cutoff=self.cutoff,reason=self.cutoff_reason,source_counts=self.journal.snapshot()['counts'],context_counts=self.context_count,failures=self.failures))
            self.observation_cutoff=now;self.input_closed=True;self.writer.close_input()
        if now>=self.drain_deadline:
            self._fault('drain_timeout');self._finish('FAILED');return
        w=self.writer.snapshot()
        if w['transport_stopped']:
            if outstanding or not self.input_closed or w['pending_events'] or w['child_returncode']!=0 or not w['payload_closed_receipt'] or self.failures:
                self._fault('incomplete_or_failed_drain');self._finish('FAILED')
            else:self._finish('MEASUREMENT_CLOSED')
    def _finish(self,state):
        if self.finished.is_set():return
        self.state=state
        if state=='FAILED':self.writer.cancel('coordinator_failed_or_timed_out')
        snapshot=self.journal.snapshot()
        self.final_result=dict(schema='measurement_control_result_v1',source_kind=self.kind,execution_branch='real_owner_event_bridge',state=state,failures=list(self.failures),
            source=snapshot['counts'],publication_terminals=dict(self.publication_terminal),publication_components=copy.deepcopy(self.components),context_counts=dict(self.context_count),
            writer=self.writer.snapshot(),admission_start=self.started,admission_cutoff=self.cutoff,cutoff_reason=self.cutoff_reason,inflight_deadline=self.inflight_deadline,drain_deadline=self.drain_deadline,
            terminal_monotonic=self.clock(),observation_cutoff=self.observation_cutoff,owner_interval_finished=self.owner_interval_finished,inflight_read=self.current_read,owner_operation=self.owner_operation,limits=self.permit.limits.__dict__,code_sha256=self.permit.source_sha256,owner_id=self.permit.owner_token,clock_epoch=self.permit.clock_epoch,
            same_read_pairs=len(self.pairs),initial_filter_history='unknown',context_window_status='requires_postflight',research_thresholds_applied=False,
            success_seal=False,physical_or_innovation_validated=False,device_stop_or_brake_sent=False)
        self.finished.set();self.binding.detach()
    def wait(self,timeout=None):
        if not self.finished.wait(timeout):return None
        return copy.deepcopy(self.final_result)
