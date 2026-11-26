"""Offline-testable borrowed-owner ingress. It owns no device or ROS client.

The real attachment specification is separate from this explicitly synthetic
harness. No activation flag can turn the harness into a device recorder.
"""
import copy,time,hashlib
from context_checks import canonical,check_context
from frames import prepare,ContractError
from passive_phases import PhaseJournal
from passive_sink import PassiveSink
from research_paths import checked_output
import offline_guard

TERMINALS={'publish_complete','publish_failed','publication_not_due','replaced_pending','dropped_expired','dropped_future','dropped_invalid_clock','dropped_on_failure','dropped_on_close','dropped_discarded','rejected_after_failure','rejected_after_close','rejected_busy','rejected_generation_change'}

class SyntheticPilotIngress:
    def __init__(self,output,identity,contract,context,budget,*,source_kind,simulation_only,external_access_allowed,sink_factory=PassiveSink,now=None):
        if source_kind!='synthetic_fixture' or simulation_only is not True or external_access_allowed is not False or not offline_guard.is_active():
            raise ValueError('synthetic harness only, with active offline guard; real host has not been bound')
        if budget.get('confirmation')!='synthetic_fixture_only':raise ValueError('fixture budget is not user approval')
        n,t=budget.get('source_read_attempts'),budget.get('max_duration_sec')
        if type(n)!=int or not 1<=n<=2000 or type(t) not in (int,float) or not 0<t<=600:raise ValueError('bounded fixture budget required')
        context_result=check_context(contract,context)
        if context_result['status']!='pass':raise ValueError('context is not covered: '+context_result['status'])
        if identity.get('camera_owner_id')!=context.get('owner_id'):raise ValueError('context owner differs')
        self.identity=copy.deepcopy(identity);self.fingerprint=canonical(identity)
        self.contract=copy.deepcopy(contract);self.context=copy.deepcopy(context)
        self.root=checked_output(output);self.sink=sink_factory(self.root,'synthetic_fixture')
        self.journal=PhaseJournal('synthetic_fixture',identity['camera_owner_id']+':synthetic-pilot',self._emit)
        self.budget=copy.deepcopy(budget);self.started=time.monotonic() if now is None else now
        self.cutoff=None;self.reason=None;self.active_read=None;self.results={};self.pairs=set();self.terminals=set();self.closed=False
        self.pair_times={};self.latencies=[];self.stop_events=[];self.native_bindings={}
        self.journal.event('recording_start',owner=identity,initial_filter_state='unknown',simulation_only=True,user_confirmation='pending',no_motion_or_brake_commands=True)
        self.journal.event('configuration_boundary',identity=identity,scope='supplied synthetic fixture; no readback queried')
        for kind in ('transforms','accepted_feedback','sdk_command','stationary_gate'):
            for row in context.get(kind,[]):self.journal.event('context_evidence',kind=kind,values=row,pre_recording_context=True)

    def _emit(self,event):
        accepted=self.sink.emit(event)
        if accepted is False:self.stop('observer_loss',time.monotonic())
        return accepted

    def stop(self,reason,now):
        if self.cutoff is None:self.cutoff=now;self.reason=reason
        elif self.reason=='confirmed_source_budget_reached' and reason!='confirmed_source_budget_reached':
            # Preserve admission cutoff, but a later drain/publication fault
            # must veto technical acceptance after the source budget was met.
            self.reason=reason
        self.stop_events.append(dict(reason=reason,observed_monotonic=now,recording_only=True))

    def tick(self,now):
        if now<self.started:self.stop('monotonic_clock_regressed',now)
        elif self.cutoff is None and now-self.started>=self.budget['max_duration_sec']:self.stop('duration_limit',now)
        counts=self.sink.counts
        if counts.get('observer_dropped') or counts.get('writer_event_errors') or counts.get('frame_validation_rejected'):self.stop('recording_evidence_loss',now)
        return self.cutoff is None

    def begin(self,identity,now):
        if self.closed:raise ValueError('closed')
        if self.active_read is not None:raise ValueError('owner read overlap forbidden')
        self.tick(now)
        if canonical(identity)!=self.fingerprint:self.stop('owner_epoch_configuration_changed',now)
        if self.journal.counts['source_started']>=self.budget['source_read_attempts']:self.stop('confirmed_source_budget_reached',now)
        if self.cutoff is not None:return None
        rid=self.journal.begin(identity);self.active_read=rid
        self.journal.event('owner_admission_time',rid,admitted_monotonic=now)
        return rid

    def stage(self,rid,name,action,error=None):
        if rid!=self.active_read:raise ValueError('stage not bound to current read')
        if action not in ('enter','complete','error'):raise ValueError('unknown stage action')
        self.journal.stage(rid,name,action,error)

    def native(self,rid,arrays,device_frames):
        if rid!=self.active_read:raise ValueError('native data not current read')
        if set(arrays)!={'color_native','depth_native'}:raise ValueError('native planes not explicit')
        if rid in self.native_bindings:raise ValueError('duplicate native input for read')
        if not isinstance(device_frames,dict) or not {'color','depth'}<=set(device_frames):raise ValueError('SDK frame identities missing')
        for frame in device_frames.values():
            if type(frame.get('frame_number'))!=int or not frame.get('timestamp_domain'):raise ValueError('SDK frame identity unknown')
        self.native_bindings[rid]=dict(device_frames=copy.deepcopy(device_frames),hashes={k:hashlib.sha256(v.tobytes()).hexdigest() for k,v in arrays.items()})
        self.journal.event('native_identity',rid,device_frames=device_frames)
        return self._emit(dict(event='source_native_input',source_kind='synthetic_fixture',read_id=rid,device_frames=copy.deepcopy(device_frames),_arrays=arrays))

    def gate(self,rid,value,observed_monotonic):
        if rid!=self.active_read:raise ValueError('gate not current read')
        self.journal.event('original_gate_result',rid,value=value,observed_monotonic=observed_monotonic,source='existing_gate_single_evaluation')
        if value is not True:self.stop('original_stationary_qualification_lost',observed_monotonic)

    def reset(self,rid,before,after,reason,now):
        if rid!=self.active_read:raise ValueError('reset not current read')
        self.journal.reset(rid,before,after,reason)
        self.stop('observed_history_reset',now)

    def end(self,rid,diagnostic,error,identity,now):
        if rid!=self.active_read or rid in self.results:raise ValueError('duplicate/unbound source end')
        result=self.journal.finish(rid,diagnostic,error,identity)
        self.results[rid]=result;self.active_read=None;self.pair_times[rid]=now
        if canonical(identity)!=self.fingerprint:self.stop('owner_epoch_configuration_changed',now)
        if result['outcome']!='complete':self.stop('source_'+result['outcome'],now)
        if len(self.results)>=self.budget['source_read_attempts']:self.stop('confirmed_source_budget_reached',now)
        self.tick(now)
        return result

    def pair(self,rid,envelope,now):
        if rid not in self.results or self.results[rid]['outcome']!='complete' or rid in self.pairs:raise ValueError('pair not bound to unique complete read')
        e=copy.deepcopy(envelope);oe=e.get('owner_evidence') or {}
        if e.get('source_kind')!='synthetic_fixture' or oe.get('source_read_id')!=rid or oe.get('owner_id')!=self.identity['camera_owner_id'] or oe.get('epoch')!=self.identity['history_epoch']:
            self.stop('pair_identity_invalid',now);raise ValueError('same-read owner/epoch binding required')
        if oe.get('configuration')!=self.identity.get('configuration'):
            self.stop('pair_configuration_changed',now);raise ValueError('same-read configuration changed')
        native=self.native_bindings.get(rid)
        if not native or native['device_frames']!=e.get('upstream_metadata',{}).get('device_frames'):
            self.stop('native_pair_sdk_binding_mismatch',now);raise ValueError('native SDK evidence not the same read')
        for name,h in native['hashes'].items():
            if name not in e.get('arrays',{}) or hashlib.sha256(e['arrays'][name].tobytes()).hexdigest()!=h:
                self.stop('native_pair_pixels_mismatch',now);raise ValueError('native plane was replaced after source observation')
        try:prepare(e)
        except (ValueError,KeyError,TypeError) as exc:
            self.stop('six_plane_binding_invalid',now);raise ValueError('six-plane binding invalid') from exc
        self.pairs.add(rid);e['owner_evidence']['phase_result']=self.results[rid]
        e['owner_evidence']['initial_history_state']=None
        e['source_input_index']=self.results[rid]['source_index']
        self.latencies.append(dict(read_id=rid,end_to_pair_observer_sec=now-self.pair_times[rid],scope='synthetic caller times, not device measurement'))
        self._emit(dict(event='source_complete_pair',read_id=rid,source_kind='synthetic_fixture',_envelope=e))

    def publication(self,rid,event,now):
        if rid not in self.results or self.results[rid]['outcome']!='complete':raise ValueError('publication not bound to completed source')
        if rid in self.terminals:raise ValueError('duplicate publication terminal')
        if event!='publish_begin' and event not in TERMINALS:raise ValueError('unsupported publication event')
        self.journal.publication(event,rid)
        if event in TERMINALS:self.terminals.add(rid)
        if event in TERMINALS-{'publish_complete'}:self.stop('publication_'+event,now)

    def context_event(self,kind,row,now):
        if kind not in ('transforms','accepted_feedback','sdk_command','stationary_gate'):raise ValueError('unknown context kind')
        self.context.setdefault(kind,[]).append(copy.deepcopy(row))
        self.journal.counts['context_received']+=1
        self.journal.event('context_evidence',kind=kind,values=row,pre_recording_context=False)
        if kind=='sdk_command':
            baseline=self.context[kind][0]
            if (row.get('names'),row.get('positions'))!=(baseline.get('names'),baseline.get('positions')):self.stop('continuous_command_changed',now)

    def finish(self,now):
        if self.closed:raise ValueError('already closed')
        if self.active_read is not None:raise ValueError('in-flight read unfinished; no seal')
        self.closed=True
        if self.cutoff is None:self.stop('explicit_fixture_stop',now)
        ctx=check_context(self.contract,self.context)
        if ctx['status']!='pass':self.reason='context_not_validated'
        complete={rid for rid,v in self.results.items() if v['outcome']=='complete'}
        missing=sorted(complete-self.terminals)
        if complete-self.pairs:self.reason='complete_source_missing_six_planes'
        if missing:self.reason='publication_terminal_unknown'
        snap=self.journal.snapshot();snap.update(outstanding_publication=missing,confirmed_request=self.budget,
            timing=dict(start=self.started,admission_cutoff=self.cutoff,drain_end=now,in_flight=0))
        result=self.sink.close(snap,self.reason)
        # Result supplement does not rewrite the reused writer's sealed result.
        return dict(source_kind='synthetic_fixture',user_confirmation='pending',context_check=ctx,recording=result,
            latencies=self.latencies,stops=self.stop_events,device_stop_claimed=False,real_verified=False,
            sdk_internal_acquisitions=None,source_publish_totals_from_observation=None,geometry_or_innovation_verified=False)
