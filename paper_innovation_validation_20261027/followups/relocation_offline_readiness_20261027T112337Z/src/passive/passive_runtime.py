"""Opt-in borrowed-owner observer. No SDK construction, setters or motion I/O.

The candidate camera owner calls these methods in its existing acquisition
thread. Real device readback is possible only after an explicit recording
request; this module is tested with clearly synthetic owners only this round.
"""
import copy
import hashlib
import io
import json
import os
from pathlib import Path
import re
import threading
import time
import uuid

from evidence import owner_evidence
from passive_phases import PhaseJournal, detached
from passive_sink import PassiveSink


def sha(value):return hashlib.sha256(value).hexdigest()


def fixed_configuration(value):
    value=detached(value)
    value.pop('stationary_temporal',None)  # Per-read evidence, not configuration.
    if isinstance(value.get('runtime_profile'),dict):value['runtime_profile'].pop('stationary_temporal',None)
    return value


class PassiveRuntime:
    def __init__(self, config, camera_config=None, ros=None, sink_factory=PassiveSink):
        if config.get('enabled') is not True:raise ValueError('explicit enabled flag required')
        from research_paths import require_simulation,checked_output
        require_simulation(config)
        checked_output(config['control_directory']);checked_output(config['output_root'])
        self.config,self.camera_config,self.ros=copy.deepcopy(config),copy.deepcopy(camera_config or {}),ros
        self.factory=sink_factory
        self.control=Path(config['control_directory'])
        self.output=Path(config['output_root'])
        self.kind=config.get('source_kind','live_observer')
        self.active=False;self.sink=None;self.journal=None;self.current_read=None
        self.last_encoder=None;self.last_encoder_monotonic=None;self.last_context={};self.context_sequence=0
        self.diagnostics={};self.completed={};self.errors=[];self.terminal=set();self.expected_publication=set();self.stamp_to_read={}
        self.requests_seen=set();self.stop_reason=None;self.finalizer=None;self.final_result=None
        self.lock=threading.RLock();self.instance=None;self.request=None;self.advanced_reference=None
        self.boundary_requested=False;self.last_status=0.;self.command_baseline=None

    def camera_owner(self, owner):
        identity=('%s:%s:%s'%(id(owner),id(getattr(owner,'pipeline',None)),id(getattr(owner,'rs',None)))).encode()
        return dict(camera_owner_id=sha(identity),history_epoch=getattr(owner,'_stationary_history_epoch',None),
            history_owner_token=self._history_token(owner),simulated=bool(getattr(owner,'simulate',False)),
            runtime_profile=detached(getattr(owner,'runtime_profile',{})),
            configured_values=detached(self.camera_config))

    @staticmethod
    def _history_token(owner):
        try:
            token=owner._stationary_history_owner()
            return None if token is None else sha(json.dumps(token,sort_keys=True,default=str).encode())
        except Exception:return None

    def bind_configuration(self,camera_config):self.camera_config=copy.deepcopy(camera_config)

    def emit(self,event):
        if self.sink is None:return False
        ok=self.sink.emit(event)
        if ok is False:self.request_stop('passive_observer_loss')
        return ok

    def observation_failed(self,method,error):
        self.errors.append(dict(method=method,error=error))
        if self.journal and self.current_read in self.journal.reads:
            self.journal.reads[self.current_read]['trace_complete']=False
        self.request_stop('passive_observation_error')

    def _advanced(self,owner,boundary):
        # Only the active owner-thread path reaches serialize_json(). No
        # sensor construction, get_option(), temperature or configuration write.
        record=dict(event='advanced_parameter_readback',boundary=boundary,source_kind=self.kind,
                    owner=self.camera_owner(owner),sampled_monotonic_sec=time.monotonic(),status='unknown')
        try:
            preset=getattr(owner,'mode_depth_preset',None)
            text=preset.advanced.serialize_json()
            raw=text.encode('utf-8');parsed=json.loads(text)
            if not isinstance(parsed.get('parameters'),dict) or len(raw)>1024**2:raise ValueError('advanced JSON invalid')
            record.update(status='recorded',raw_sha256=sha(raw),_blobs={'advanced_parameters.original.json':raw})
        except Exception as exc:record['reason']=type(exc).__name__+': '+str(exc)
        self.emit(record)
        self.advanced_reference={k:v for k,v in record.items() if k not in ('_blobs','owner')}
        self.advanced_reference['camera_owner_id']=record['owner']['camera_owner_id']
        self.advanced_reference['sampled_history_epoch']=record['owner']['history_epoch']
        self.advanced_reference['scope']='boundary readback reference, NOT an asserted fresh per-frame device query'
        return record

    def start(self,owner,request):
        if self.kind!='synthetic_fixture':raise ValueError('only explicit synthetic_fixture enabled branch is allowed in offline copy')
        if self.active or (self.finalizer and self.finalizer.is_alive()):raise ValueError('recording already active/draining')
        if request.get('confirmation')!='confirmed' or request.get('fixed_view_only') is not True:
            raise ValueError('explicit confirmed fixed-view request required; no automatic 30+150')
        n=request.get('source_read_attempts')
        if type(n) is not int or not 1<=n<=2000:raise ValueError('confirmed source-read count required')
        if not 0<float(request.get('max_duration_sec',0))<=600:raise ValueError('bounded duration required')
        name=request.get('session_name','')
        if not re.fullmatch(r'[A-Za-z0-9][A-Za-z0-9_.-]{0,95}',name):raise ValueError('new safe session name required')
        actual=self.camera_owner(owner)
        if self.kind=='live_observer' and actual['simulated']:raise ValueError('simulated camera cannot be recorded as real')
        if self.camera_config.get('async_publication_enabled') is not True:
            raise ValueError('passive full-source capture requires existing async mode; no reconfiguration')
        mode=actual['runtime_profile'].get('mode_depth_preset',{})
        if (mode.get('mode'),mode.get('preset'))!=(request.get('target_mode','unknown'),request.get('target_preset','high_accuracy')):
            raise ValueError('actual mode/preset differs; recording will not change it')
        required=('sdk_command','accepted_feedback','tf','tf_static') if self.kind=='live_observer' else ()
        with self.lock:initial_context=copy.deepcopy(self.last_context)
        missing=[k for k in required if k not in initial_context]
        if missing:raise ValueError('required continuous context unknown: '+','.join(missing))
        if self.kind=='live_observer' and request.get('require_stationary_gate',True):
            if self.last_encoder is not True or self.last_encoder_monotonic is None or time.monotonic()-self.last_encoder_monotonic>.25:
                raise ValueError('existing stationary gate unknown or stale; no extra provider call')
        if request.get('expected_camera_owner_id')!=actual['camera_owner_id']:raise ValueError('camera instance changed')
        self.instance=actual['camera_owner_id']+':'+uuid.uuid4().hex
        self.sink=self.factory(self.output/name,self.kind)
        self.journal=PhaseJournal(self.kind,self.instance,self.emit)
        self.request=copy.deepcopy(request);self.started=time.monotonic();self.active=True
        self.current_read=None;self.boundary_requested=False;self.stop_reason=None
        self.source_admission_cutoff=None
        self.initial_configuration=fixed_configuration(self.camera_config)
        self.initial_runtime_profile=fixed_configuration(actual['runtime_profile'])
        self.errors=[];self.completed={};self.diagnostics={};self.terminal=set();self.expected_publication=set();self.stamp_to_read={}
        command=initial_context.get('sdk_command',{}).get('values',{})
        self.command_baseline=(tuple(command.get('name',())),tuple(command.get('position',()))) if isinstance(command,dict) and command.get('position') is not None else None
        self.journal.event('recording_start',request=request,owner=actual,initial_filter_state='unknown',no_motion_command_sent=True)
        self._configuration_snapshot(owner,actual)
        self._advanced(owner,'session_start')
        if self.advanced_reference['status']=='unknown' and request.get('require_advanced_readback',True):
            self.request_stop('advanced_readback_unavailable')
        for kind,entry in initial_context.items():self.emit(dict(entry,pre_recording_context=True))
        self._context_configuration()

    def _configuration_snapshot(self,owner,actual):
        raw=json.dumps(actual,sort_keys=True,ensure_ascii=False,allow_nan=False).encode()
        self.emit(dict(event='configuration_snapshot',source_kind=self.kind,sha256=sha(raw),
            representation='canonical JSON of existing owner/configuration values; not new sensor option queries',
            _blobs={'configuration.canonical.json':raw}))
        preset=getattr(owner,'mode_depth_preset',None)
        baseline=getattr(preset,'baseline',None)
        if isinstance(baseline,str):
            raw=baseline.encode()
            self.emit(dict(event='loaded_preset_baseline',source_kind=self.kind,sha256=sha(raw),
                representation='exact in-memory baseline JSON string; not asserted original file bytes',
                declared_baseline_sha256=getattr(preset,'baseline_hash',None),_blobs={'preset.loaded.json':raw}))
        else:self.journal.event('loaded_preset_baseline_unknown',reason='existing owner has no readable in-memory baseline')
        paths={Path(__file__).resolve()}
        for cls in type(owner).__mro__:
            method=cls.__dict__.get('read')
            if hasattr(method,'__code__'):paths.add(Path(method.__code__.co_filename).resolve())
        for path in sorted(paths):
            try:
                raw=path.read_bytes()
                self.emit(dict(event='loaded_source_file',source_kind=self.kind,path=str(path),sha256=sha(raw),
                    _blobs={path.name+'.source':raw}))
            except Exception as exc:self.journal.event('loaded_source_file_unknown',path=str(path),reason=str(exc))

    def _context_configuration(self):
        if self.ros is None:return
        for name in ('/handeye','/robot_description'):
            try:
                value=self.ros.get_param(name,{})
                self.journal.event('context_configuration',name=name,value=value)
                if name=='/handeye' and isinstance(value,dict) and value.get('calibration_file'):
                    p=Path(os.path.expandvars(value['calibration_file'])).expanduser()
                    raw=p.read_bytes()
                    if len(raw)>4*1024**2:raise ValueError('calibration file bound exceeded')
                    self.emit(dict(event='calibration_copy',source_kind=self.kind,path=str(p),sha256=sha(raw),_blobs={'calibration.original':raw}))
            except Exception as exc:self.journal.event('context_configuration_unknown',name=name,reason=str(exc))

    def begin_read(self,owner):
        if not self.active or self.boundary_requested:
            self.current_read=None
            return None
        actual=self.camera_owner(owner)
        if actual['camera_owner_id']!=self.request['expected_camera_owner_id']:
            self.request_stop('camera_owner_changed');return None
        if (fixed_configuration(self.camera_config)!=self.initial_configuration or
                fixed_configuration(actual['runtime_profile'])!=self.initial_runtime_profile):
            self.request_stop('configuration_or_profile_changed');return None
        mode=actual['runtime_profile'].get('mode_depth_preset',{})
        if (mode.get('mode'),mode.get('preset'))!=(self.request.get('target_mode','unknown'),self.request.get('target_preset','high_accuracy')):
            self.request_stop('actual_mode_or_preset_mismatch');return None
        self.current_read=self.journal.begin(actual)
        return self.current_read

    def diagnostic_reference(self,read_id,diagnostic):
        if read_id is not None:self.diagnostics[read_id]=diagnostic

    def stage(self,read_id,name,action,error=None,error_identity=None):
        if read_id in (self.journal.reads if self.journal else {}):self.journal.stage(read_id,name,action,error,error_identity)

    def encoder_evidence(self,read_id,active):
        self.last_encoder=bool(active)
        self.last_encoder_monotonic=time.monotonic()
        if read_id is not None:
            self.journal.event('encoder_qualification',read_id,value=bool(active),source='actual existing gate result; provider not called again')
            if not active and self.request.get('require_stationary_gate',True):self.request_stop('stationary_evidence_not_qualified')

    def raw_frames(self,owner,read_id,frames,device_frames):
        if read_id is None:return
        arrays={};unknown=[]
        for name,getter in [('color_native','get_color_frame'),('depth_native','get_depth_frame')]:
            try:
                import numpy as np
                frame=getattr(frames,getter)()
                if not frame:raise ValueError('SDK frame absent')
                arrays[name]=np.asanyarray(frame.get_data())
            except Exception as exc:unknown.append(dict(plane=name,reason=str(exc)))
        self.emit(dict(event='source_native_input',source_kind=self.kind,read_id=read_id,
                       device_frames=detached(device_frames),unknown_planes=unknown,_arrays=arrays))

    def history_reset(self,read_id,before,after,reason):
        if self.active and self.journal and read_id is not None:self.journal.reset(read_id,before,after,reason)

    def regional_reset(self,read_id):
        if self.active and self.journal and read_id is not None:self.journal.event('regional_history_reset',read_id,reason='actual regional.reset call; caller reason not guessed')

    def end_read(self,owner,read_id,diagnostic,error,returned):
        if read_id is None:return
        d=diagnostic if diagnostic is not None else self.diagnostics.get(read_id,{})
        result=self.journal.finish(read_id,d or {},error,self.camera_owner(owner))
        self.completed[read_id]=result
        if result['outcome']!='complete':
            self.terminal.add(read_id)
            if self.request.get('stop_on_source_error',True):self.request_stop('source_'+result['outcome'])
        else:self.expected_publication.add(read_id)
        if self.journal.counts['source_started']>=self.request['source_read_attempts']:
            self.request_stop(self.stop_reason or 'confirmed_source_budget_reached')

    def complete_pair(self,owner,color,depth,stamp_ns,read_monotonic,camera_config):
        read_id=getattr(owner,'_passive_read_id',None)
        if read_id is None or read_id not in self.completed:return
        from alicia_flexible_grasp.vision.upstream_capture import descriptor
        payload=getattr(owner,'last_upstream_pair',None)
        if payload is None:
            self.journal.event('source_pair_unknown',read_id,reason='complete upstream planes unavailable')
            self.request_stop('source_planes_unavailable');return
        activation=camera_config.get('runtime_profile',{}).get('geometry_activation_stamp_ns')
        meta=descriptor(payload,color,depth,stamp_ns,activation)
        self.stamp_to_read[stamp_ns]=read_id
        if self.kind=='synthetic_fixture':meta['synthetic_fixture']=True
        actual=self.camera_owner(owner)
        ev=owner_evidence(meta,self.kind,owner_id=actual['camera_owner_id'],epoch=actual['history_epoch'],
            configuration=actual,reset_reason=None,initial_history_state=None)
        ev['advanced_parameters_reference']=copy.deepcopy(self.advanced_reference)
        ev['source_read_id']=read_id;ev['phase_result']=self.completed[read_id]
        with self.lock:
            ev['context_sequences']={k:dict(sequence=v['sequence'],received_monotonic=v['received_monotonic'],publisher=v['publisher']) for k,v in self.last_context.items()}
        meta['recording_owner_evidence']=ev;meta['_passive_read_id']=read_id
        envelope=dict(source_kind=self.kind,upstream_metadata=meta,
            arrays=dict(payload['arrays'],rgb=color,depth_processed=depth),owner_evidence=ev,
            configured_values=detached(camera_config),source_input_index=self.completed[read_id]['source_index'],
            source_provenance=dict(read_id=read_id,source='actual camera owner before publication; no stage replay'))
        self.emit(dict(event='source_complete_pair',source_kind=self.kind,read_id=read_id,capture_id=meta['capture_id'],_envelope=envelope))

    def publication(self,event,snapshot=None,read_id=None,**fields):
        if not self.active or self.journal is None:return
        if snapshot is not None:
            upstream=getattr(snapshot,'upstream',None)
            read_id=getattr(snapshot,'passive_read_id',None) or (upstream or {}).get('metadata',{}).get('_passive_read_id')
        if read_id is None:return
        self.journal.publication(event,read_id,**fields)
        if event in ('publish_complete','publish_failed','publication_not_due','replaced_pending','dropped_expired','dropped_future',
                     'dropped_invalid_clock','dropped_on_failure','dropped_on_close','dropped_discarded',
                     'rejected_after_failure','rejected_after_close','rejected_busy','rejected_generation_change'):
            self.terminal.add(read_id)
            if event!='publish_complete':self.request_stop('publication_'+event)

    def publication_component(self,component,action,stamp_ns,error=None):
        if not self.active or self.journal is None:return
        read_id=self.stamp_to_read.get(stamp_ns)
        if read_id is None:
            self.journal.event('publication_component_unbound',component=component,action=action,stamp_ns=stamp_ns,error=error)
            return
        with self.journal.lock:
            key='publication_'+component+'_'+action
            self.journal.counts[key]=self.journal.counts.get(key,0)+1
            self.journal.event('publication_component',read_id,component=component,action=action,stamp_ns=stamp_ns,error=error,
                meaning='ROS publish API call only; not observer delivery or disk write acknowledgement')

    def context(self,kind,message,received_monotonic=None):
        with self.lock:
            self.context_sequence+=1
            sequence=self.context_sequence
        data=io.BytesIO();unknown=None
        try:message.serialize(data);blob=data.getvalue()
        except Exception as exc:blob=None;unknown=str(exc)
        from frozen_helpers import legacy
        event=dict(event='continuous_context',source_kind=self.kind,kind=kind,sequence=sequence,
            received_monotonic=time.monotonic() if received_monotonic is None else received_monotonic,
            values=legacy.jsonable(message),publisher=(getattr(message,'_connection_header',None) or {}).get('callerid'),
            serialization_unknown=unknown)
        event['message_type']=getattr(message,'_type',None)
        event['md5sum']=getattr(message,'_md5sum',None)
        if blob is not None:
            event['_blobs']={kind+'.rosmsg':blob}
            definition=getattr(message,'_full_text',None)
            if isinstance(definition,str):event['_blobs'][kind+'.definition.msg']=definition.encode()
        with self.lock:self.last_context[kind]=event
        with self.lock:
            if self.active:
                with self.journal.lock:
                    self.journal.counts['context_received']+=1
                    key='context_'+kind+'_received'
                    self.journal.counts[key]=self.journal.counts.get(key,0)+1
                    self.emit(event)
                if kind=='sdk_command':
                    positions=(tuple(getattr(message,'name',())),tuple(getattr(message,'position',())))
                    if self.command_baseline is None:self.command_baseline=positions
                    elif positions!=self.command_baseline:self.request_stop('command_changed_during_fixed_view_recording')

    def request_stop(self,reason):
        if self.active:
            if not self.boundary_requested:self.source_admission_cutoff=time.monotonic()
            self.boundary_requested=True;self.stop_reason=reason

    def owner_boundary(self,owner,reason):
        if not self.active:return
        self.journal.event('owner_lifecycle_boundary',reason=reason,owner=self.camera_owner(owner),
            end_parameter_readback='unknown; no extra SDK call during lifecycle transition')
        self.request_stop(reason)
        self._close(None)

    def poll(self,owner=None):
        if self.active:
            counts=getattr(self.sink,'counts',{})
            frame_counts=getattr(getattr(self.sink,'frames',None),'counts',{})
            if counts.get('writer_event_errors',0) or counts.get('frame_validation_rejected',0) or frame_counts.get('write_failed',0):
                self.request_stop('passive_writer_failure')
            if self.request.get('request_id'):
                stop_file=self.control/('stop_'+self.request['request_id']+'.json')
                if stop_file.is_file():self.request_stop('client_requested_recording_stop')
            if time.monotonic()-self.started>self.request['max_duration_sec']:self.request_stop('duration_limit')
            if self.boundary_requested and self.expected_publication<=self.terminal:
                self._close(owner)
            elif self.boundary_requested and time.monotonic()-self.started>self.request['max_duration_sec']+2:
                self.stop_reason='publication_terminal_evidence_timeout';self._close(owner)
            return
        if owner is None or self.finalizer and self.finalizer.is_alive():return
        if not self.control.is_dir():return
        if time.monotonic()-self.last_status>.5:
            self.last_status=time.monotonic()
            status=dict(schema='passive_owner_status_v2',enabled=True,owner=self.camera_owner(owner),
                        stationary_gate=self.last_encoder,recording_active=False,source_kind=self.kind,
                        context_available=sorted(self.last_context),last_errors=self.errors[-8:],
                        output_root=str(self.output),status_monotonic_sec=time.monotonic(),
                        stationary_gate_observed_monotonic=self.last_encoder_monotonic)
            temp=self.control/'status.next.json';temp.write_text(json.dumps(status,allow_nan=False));temp.replace(self.control/'status.json')
        for p in sorted(self.control.glob('request_*.json')):
            if str(p) in self.requests_seen:continue
            self.requests_seen.add(str(p))
            request=json.loads(p.read_text())
            if time.time()>request.get('expires_wall_sec',0):continue
            try:self.start(owner,request)
            except Exception as exc:
                self.errors.append(dict(method='recording_request',error=str(exc)))
                rejected=p.with_suffix('.rejected.json')
                if not rejected.exists():rejected.write_text(json.dumps(dict(status='not_started',reason=str(exc)),allow_nan=False))
            break

    def _close(self,owner):
        with self.lock:
            if not self.active:return
            self.active=False  # Close the context interval before final readback/drain.
        before=self.advanced_reference
        if owner is not None:
            actual=self.camera_owner(owner)
            if actual['camera_owner_id']!=self.request['expected_camera_owner_id']:
                self.stop_reason='camera_owner_changed'
            elif (fixed_configuration(self.camera_config)!=self.initial_configuration or
                  fixed_configuration(actual['runtime_profile'])!=self.initial_runtime_profile):
                self.stop_reason='configuration_or_profile_changed'
            self._advanced(owner,'session_end')
            if self.advanced_reference.get('status')!='recorded':self.stop_reason='advanced_end_readback_unavailable'
            elif before and before.get('raw_sha256')!=self.advanced_reference.get('raw_sha256'):
                self.stop_reason='advanced_parameters_changed_during_recording'
        else:
            self.journal.event('advanced_parameter_readback_unknown',boundary='session_end',
                reason='owner unavailable or lifecycle boundary; no SDK query attempted')
        self.journal.event('recording_source_boundary',reason=self.stop_reason,
            outstanding_publication=sorted(self.expected_publication-self.terminal),observer_errors=self.errors)
        sink,phase,reason=self.sink,self.journal.snapshot(),self.stop_reason
        phase['confirmed_request']=copy.deepcopy(self.request)
        phase['outstanding_publication']=sorted(self.expected_publication-self.terminal)
        phase['timing']=dict(owner_interval_monotonic_start=self.started,
            source_admission_cutoff_monotonic_sec=self.source_admission_cutoff,
            owner_interval_monotonic_end=time.monotonic(),
            owner_interval_wall_sec=time.monotonic()-self.started,
            read_wall_sum_sec=sum(r['diagnostic'].get('total_sec',0.) for r in self.completed.values()),
            meaning='owner interval and original read diagnostic wall time include waiting and scheduling; not CPU-only or device-only time')
        def finish():
            try:self.final_result=sink.close(phase,reason)
            except BaseException as exc:
                failure=dict(method='seal',error=str(exc),status='failed_no_verified_master_seal',source_kind=self.kind)
                self.errors.append(failure)
                try:
                    with (sink.root/'FAILED.json').open('x',encoding='utf-8') as f:json.dump(failure,f)
                except Exception:pass  # Disk failure can also prevent its receipt; never invent a seal.
        self.finalizer=threading.Thread(target=finish,name='passive-recording-seal',daemon=True);self.finalizer.start()
