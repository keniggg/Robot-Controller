"""Default-off exact arrival evidence observer; no geometry or motion authority.

Copies only actual post-arrival processing calls. All original functions execute
once with unchanged objects, and their result or exception is preserved. Missing
or overflowed observations invalidate this dataset, never the algorithm result.
"""
from copy import deepcopy
from dataclasses import fields,is_dataclass
import functools
import hashlib
import importlib
import inspect
import io
import json
import os
from pathlib import Path
import queue
import threading
import time

from .evidence import reference,write_new,checked_path

# TaskClock selects only original module globals. This SV module is excluded;
# capture these builtins once and record their actual identity in configuration.
_WALL_NS=time.perf_counter_ns
_CPU_NS=time.thread_time_ns
MAX_FRAMES=96
MAX_RECORDS=2048
MAX_LEASES=2
MAX_APPEARANCE_CALLS=64
MAX_PENDING_BYTES=64*1024**2
MAX_RECORD_BYTES=32*1024**2
MAX_TOTAL_BYTES=512*1024**2
MAX_FREEZE_CALLS=16
CLOSE_WAIT_BUDGET_NS=2_000_000_000


class _Copy:
    def __init__(self):self.arrays={};self.bytes=0
    def value(self,value):
        import numpy as np
        if isinstance(value,np.ndarray):
            if value.dtype.hasobject:raise ValueError('object capture array forbidden')
            if value.nbytes>MAX_RECORD_BYTES-self.bytes:raise ValueError('capture record byte limit')
            key='array_%03d'%len(self.arrays);copied=np.array(value,copy=True,order='K')
            copied.setflags(write=False);self.arrays[key]=copied;self.bytes+=copied.nbytes
            return dict(array=key,dtype=copied.dtype.str,shape=list(copied.shape),
                original_strides=list(value.strides),original_writeable=bool(value.flags.writeable))
        if isinstance(value,np.generic):return self.value(value.item())
        if isinstance(value,bytes):return dict(bytes_array=self.value(np.frombuffer(value,dtype=np.uint8)))
        if is_dataclass(value):
            if type(value).__name__ not in ('Config','Candidate','Segmentation','FrozenReference'):
                raise ValueError('unsupported capture dataclass '+type(value).__name__)
            return dict(dataclass=type(value).__name__,fields={f.name:self.value(getattr(value,f.name)) for f in fields(value)})
        if isinstance(value,tuple):return dict(tuple=[self.value(v) for v in value])
        if isinstance(value,list):return [self.value(v) for v in value]
        if isinstance(value,dict):
            if not all(isinstance(k,str) for k in value):raise ValueError('non-string capture mapping')
            return {k:self.value(v) for k,v in value.items()}
        if isinstance(value,float) and not np.isfinite(value):return dict(nonfinite_float=repr(value))
        if value is None or type(value) in (str,int,float,bool):return value
        raise ValueError('unsupported capture value '+type(value).__name__)


def _message(value):
    stream=io.BytesIO();value.serialize(stream)
    return dict(type=value._type,md5sum=value._md5sum,wire_bytes=stream.getvalue())


def _reference(value):
    if value is None:return None
    # Never call features(): only the original algorithm may create its cache.
    result={name:getattr(value,name) for name in ('source_ns','bgr','mask','valid','histogram','contour')}
    result['features']=getattr(value,'_features',None)
    result['feature_digest']=getattr(result['features'],'digest',None)
    result['features_not_invoked']=result['features'] is None
    # Common measured-face evidence is outside this minimal recorder's replay
    # scope. Its absence is explicit, rather than manufacturing a replacement.
    face=getattr(value,'measured_face',None)
    result['measured_face_present']=face is not None
    result['measured_face_reference_digest']=getattr(getattr(face,'reference',None),'digest',None)
    result['measured_face_source_binding_sha256']=getattr(getattr(face,'source',None),'binding_sha256',None)
    return result


def _callable_reference(value):
    """Describe the actual callable; never invoke a clock/check/cache."""
    try:path=inspect.getsourcefile(value)
    except (TypeError,OSError):path=None
    code=getattr(value,'__code__',None)
    return dict(callable=callable(value),module=getattr(value,'__module__',None),
        qualname=getattr(value,'__qualname__',None),builtin=inspect.isbuiltin(value),
        first_line=getattr(code,'co_firstlineno',None),source=reference(path) if path else None)


def _measured_source(value):
    # FrozenMeasuredFaceSource is not a dataclass. Its stored raw depth is
    # observed directly; metric_depth(), features and transforms are not run.
    names=('raw_depth','encoding','depth_scale','intrinsics','transform','plane',
        'config_json','source_ns','source_id','rgb_sha256','whole_mask_sha256',
        'depth_sha256','binding_sha256')
    return dict(type=type(value).__name__,fields={name:getattr(value,name,None) for name in names},
        metric_depth_not_invoked=True)


def _measured_face_return(value,source):
    # The common-face algorithm remains outside this recorder's replay scope.
    # Observe already-created source/reference identities and its own audit;
    # never construct the optional dense/affine/training features ourselves.
    face_source=getattr(value,'source',None);dense=getattr(value,'reference',None)
    return dict(returned_none=value is None,type=type(value).__name__,
        source_is_actual_input=face_source is source,
        source_binding_sha256=getattr(face_source,'binding_sha256',None),
        reference_digest=getattr(dense,'digest',None),
        reference_source_stamp_ns=getattr(dense,'source_stamp_ns',None),
        audit_json=getattr(value,'audit_json',None),complete_common_face_replay_claimed=False)


class ArrivalCapture:
    def __init__(self,module,output):
        if os.environ.get('INTEGRATED_SANDBOX')!='1':raise ValueError('arrival capture requires kernel isolation')
        host=os.environ.get('INTEGRATED_HOST_NET_NS');current=os.readlink('/proc/self/ns/net')
        if not host or current==host:raise ValueError('arrival capture requires private namespace')
        self.output=Path(output);root=Path(os.environ['SIMULATION_VALIDATION_OUTPUT'])
        if not self.output.is_absolute() or self.output.resolve()!=self.output or root.resolve() not in self.output.parents:
            raise ValueError('arrival capture outside bound isolated output')
        if not inspect.isbuiltin(_WALL_NS) or _WALL_NS.__module__!='time':raise ValueError('real capture clock required')
        self.output.mkdir();self.lock=threading.RLock();self.local=threading.local()
        self.queue=queue.Queue(maxsize=32);self.pending=0;self.total=0;self.max_pending=0
        self.frames=0;self.records=0;self.written=0;self.dropped=0;self.inflight=0
        self.copy_ns=0;self.copy_cpu_ns=0;self.write_ns=0;self.errors=[];self.receipts=[]
        self.durable_bytes=0;self.array_cache={};self.array_reuses=0
        self.patches=[];self.pairs={};self.leases=set();self.closed=False
        self.freeze_calls=0;self.freeze_inflight=0
        self.module=module
        self.thread=threading.Thread(target=self._writer,name='arrival-evidence-writer',daemon=True)
        write_new(self.output/'configuration.json',dict(schema=1,kind='exact_arrival_input_observer',
            maximum_source_frames=MAX_FRAMES,maximum_records=MAX_RECORDS,queue_items=32,
            maximum_leases=MAX_LEASES,maximum_appearance_calls_per_frame=MAX_APPEARANCE_CALLS,
            maximum_pending_bytes=MAX_PENDING_BYTES,maximum_record_bytes=MAX_RECORD_BYTES,
            maximum_total_array_bytes=MAX_TOTAL_BYTES,default_enabled=False,
            maximum_freeze_calls=MAX_FREEZE_CALLS,
            observer_close_wait_budget_sec=CLOSE_WAIT_BUDGET_NS/1e9,
            premotion_freeze_hook_available=hasattr(module,'freeze_measured_face'),
            observer_source=reference(__file__),original_node_source=reference(inspect.getsourcefile(module.UnknownTabletopPerception)),
            clock=dict(name=_WALL_NS.__name__,module=_WALL_NS.__module__,builtin=inspect.isbuiltin(_WALL_NS),domain='actual host perf_counter_ns'),
            capture_scope='actual premotion measured-face freeze and post-arrival requalifying calls; no extra TF/feedback/features',
            complete_common_measured_face_replay_supported=False,world_truth_used=False,
            acceptance_or_timestamp_changed=False,motion_authorized=False,hardware_connected=False))
        self.thread.start()
        try:self._install()
        except BaseException as exc:
            self.error('install',exc)
            try:self.close()
            except BaseException as close_error:self.error('install_close',close_error)
            raise

    def error(self,stage,exc):
        with self.lock:
            if len(self.errors)<32:self.errors.append(dict(stage=stage,type=type(exc).__name__,message=str(exc)[:1000]))

    def diagnostic(self,stage,call):
        try:return call()
        except BaseException as exc:self.error(stage,exc)

    def enqueue(self,kind,value):
        began=_WALL_NS();cpu=_CPU_NS()
        try:
            snapshot=_Copy();structure=snapshot.value(value)
            encoded=json.dumps(structure,sort_keys=True,allow_nan=False).encode()
            size=snapshot.bytes+len(encoded)
            with self.lock:
                if (self.closed or self.records>=MAX_RECORDS or self.pending+size>MAX_PENDING_BYTES
                        or self.queue.full()):
                    self.dropped+=1;self.error('enqueue',ValueError('bounded capture overflow'));return
                self.records+=1;index=self.records;self.pending+=size;self.total+=size
                self.max_pending=max(self.max_pending,self.pending)
                self.queue.put_nowait((index,kind,structure,snapshot.arrays,size))
        finally:
            with self.lock:self.copy_ns+=_WALL_NS()-began;self.copy_cpu_ns+=_CPU_NS()-cpu

    def _writer(self):
        import numpy as np
        while True:
            item=self.queue.get()
            if item is None:return
            index,kind,structure,arrays,size=item;began=_WALL_NS()
            try:
                refs={}
                for name,value in arrays.items():
                    # One source/reference array may occur in several actual
                    # calls. Deduplicate losslessly by dtype/shape/pixel bytes;
                    # a cache hit still verifies the existing file's SHA.
                    raw=io.BytesIO();np.save(raw,value,allow_pickle=False);payload=raw.getvalue()
                    key=hashlib.sha256(payload).hexdigest()
                    if key in self.array_cache:
                        ref=self.array_cache[key];checked_path(ref)
                        self.array_reuses+=1
                    else:
                        if self.durable_bytes+len(payload)>MAX_TOTAL_BYTES:raise ValueError('durable capture byte limit')
                        path=self.output/('array_'+key+'.npy')
                        with path.open('xb') as stream:stream.write(payload)
                        got=np.load(path,allow_pickle=False)
                        if got.dtype!=value.dtype or got.shape!=value.shape or got.tobytes()!=value.tobytes():
                            raise ValueError('capture array readback differs')
                        ref=reference(path)
                        if ref['sha256']!=key:raise ValueError('capture file SHA differs')
                        self.array_cache[key]=ref;self.durable_bytes+=len(payload)
                    refs[name]=ref
                record=dict(schema=1,index=index,kind=kind,structure=structure,arrays=refs,
                    observer_diagnostic_only=True)
                raw=(json.dumps(record,sort_keys=True,indent=2,allow_nan=False)+'\n').encode()
                if self.durable_bytes+len(raw)>MAX_TOTAL_BYTES:raise ValueError('durable capture metadata byte limit')
                receipt=write_new(self.output/('record_%04d.json'%index),record)
                self.durable_bytes+=len(raw)
                with self.lock:self.written+=1;self.receipts.append(receipt)
            except BaseException as exc:self.error('writer',exc)
            finally:
                with self.lock:self.pending-=size;self.write_ns+=_WALL_NS()-began

    def patch(self,owner,name,wrapper):
        original=getattr(owner,name);value=wrapper(original)
        setattr(owner,name,value);self.patches.append((owner,name,original,value))

    def _install(self):
        capture=self;cls=self.module.UnknownTabletopPerception
        def pair_wrapper(original):
            @functools.wraps(original)
            def call(owner,color,depth,*args,**kwargs):
                result=original(owner,color,depth,*args,**kwargs)
                def save():
                    key=(id(owner),id(color),id(depth),color.header.stamp.to_nsec(),depth.header.stamp.to_nsec())
                    with capture.lock:
                        capture.pairs[key]=deepcopy(result)
                        if len(capture.pairs)>128:capture.pairs.pop(next(iter(capture.pairs)))
                capture.diagnostic('actual_pair_timing',save);return result
            return call
        self.patch(self.module.RgbdIngressTiming,'pair',pair_wrapper)

        def measurement_wrapper(original):
            @functools.wraps(original)
            def call(node,source,*args,**kwargs):
                context=None
                def begin():
                    nonlocal context
                    pending=getattr(node,'_observation_measurement',None)
                    if (source is None or pending is None or pending['request'].get('state')!='requalifying'
                            or source[0].header.stamp.to_nsec()<=pending['request']['arrival_stamp_ns']):return
                    with capture.lock:
                        lease=pending['request']['lease_id']
                        if lease not in capture.leases and len(capture.leases)>=MAX_LEASES:
                            capture.dropped+=1;raise ValueError('capture lease limit')
                        capture.leases.add(lease)
                        if capture.frames>=MAX_FRAMES:
                            capture.dropped+=1;raise ValueError('capture frame limit')
                        capture.frames+=1;index=capture.frames
                    color,depth=source
                    key=(id(node._frame_arrivals),id(color),id(depth),color.header.stamp.to_nsec(),depth.header.stamp.to_nsec())
                    context=dict(frame_index=index,node=node,confirmation=pending['confirmation'],
                        source_ns=color.header.stamp.to_nsec(),entered_wall_ns=_WALL_NS(),appearance_calls=0)
                    capture.enqueue('source',dict(frame_index=index,source_ns=context['source_ns'],
                        request=pending['request'],raw_rgb=_message(color),raw_depth=_message(depth),
                        actual_pair_timing=capture.pairs.get(key),actual_pair_timing_missing=key not in capture.pairs,
                        measurement_entry_wall_ns=context['entered_wall_ns']))
                    if key not in capture.pairs:raise ValueError('actual pair timing receipt missing')
                capture.diagnostic('measurement_begin',begin)
                previous=getattr(capture.local,'frame',None);capture.local.frame=context
                with capture.lock:capture.inflight+=context is not None
                exception=None
                try:return original(node,source,*args,**kwargs)
                except BaseException as exc:exception=exc;raise
                finally:
                    if context is not None:
                        capture.diagnostic('measurement_end',lambda:capture.enqueue('measurement_end',dict(
                            frame_index=context['frame_index'],source_ns=context['source_ns'],
                            returned_wall_ns=_WALL_NS(),original_exception=None if exception is None else dict(type=type(exception).__name__,message=str(exception)),
                            actual_status=deepcopy(getattr(node,'_observation_measurement_status',None)))))
                        with capture.lock:capture.inflight-=1
                    capture.local.frame=previous
            return call
        self.patch(cls,'_process_observation_measurement',measurement_wrapper)

        def request_wrapper(original):
            @functools.wraps(original)
            def call(node,message,*args,**kwargs):
                entered=_WALL_NS()
                capture.diagnostic('request_ingress',lambda:capture.enqueue('request_callback',dict(
                    raw_request=_message(message),entered_wall_ns=entered)))
                previous=getattr(capture.local,'request',None)
                capture.local.request=dict(node=node,entered_wall_ns=entered)
                exception=None
                try:return original(node,message,*args,**kwargs)
                except BaseException as exc:exception=exc;raise
                finally:
                    capture.diagnostic('request_return',lambda:capture.enqueue('request_callback_return',dict(
                        entered_wall_ns=entered,returned_wall_ns=_WALL_NS(),original_exception=None if exception is None else dict(
                            type=type(exception).__name__,message=str(exception)))))
                    capture.local.request=previous
            return call
        self.patch(cls,'_observation_measurement_request_cb',request_wrapper)

        if hasattr(self.module,'freeze_measured_face'):
            def freeze_wrapper(original):
                signature=inspect.signature(original);original_ref=_callable_reference(original)
                @functools.wraps(original)
                def call(*args,**kwargs):
                    context=None;source=None;entered=_WALL_NS()
                    def begin():
                        nonlocal context,source
                        request=getattr(capture.local,'request',None)
                        with capture.lock:
                            if capture.freeze_calls>=MAX_FREEZE_CALLS:
                                capture.dropped+=1;raise ValueError('capture freeze call limit')
                            capture.freeze_calls+=1;capture.freeze_inflight+=1
                            context=dict(freeze_call_index=capture.freeze_calls,entered_wall_ns=entered,
                                request_callback_entered_wall_ns=request['entered_wall_ns'] if request else None)
                        # Binding only observes arguments. It neither calls a
                        # supplied validator/clock nor replaces any original arg.
                        bound=signature.bind(*args,**kwargs).arguments;source=bound.get('source')
                        clock=bound.get('clock',signature.parameters['clock'].default)
                        capture.enqueue('freeze_measured_face_input',dict(**context,original_function=original_ref,
                            positional_argument_count=len(args),keyword_argument_names=tuple(kwargs),
                            source=_measured_source(source),bgr=bound.get('bgr'),whole_mask=bound.get('whole_mask'),
                            rgb_valid=bound.get('rgb_valid'),deadline_monotonic=bound.get('deadline_monotonic'),
                            check_current=_callable_reference(bound.get('check_current')),
                            clock=_callable_reference(clock),clock_explicitly_supplied='clock' in bound,
                            features_tf_depth_conversion_not_invoked=True))
                    capture.diagnostic('freeze_measured_face_input',begin)
                    exception=None;returned=None;original_started=_WALL_NS()
                    try:
                        returned=original(*args,**kwargs);return returned
                    except BaseException as exc:exception=exc;raise
                    finally:
                        if context is not None:
                            def finish():
                                capture.enqueue('freeze_measured_face_return',dict(**context,
                                    original_function=original_ref,original_started_wall_ns=original_started,
                                    returned_wall_ns=_WALL_NS(),original_called_once=True,
                                    actual_return=_measured_face_return(returned,source) if exception is None else None,
                                    actual_exception=None if exception is None else dict(
                                        type=type(exception).__name__,message=str(exception))))
                            capture.diagnostic('freeze_measured_face_return',finish)
                            with capture.lock:capture.freeze_inflight-=1
                return call
            self.patch(self.module,'freeze_measured_face',freeze_wrapper)

        def feedback_wrapper(original):
            @functools.wraps(original)
            def call(node,stamp,epoch,*args,**kwargs):
                ctx=getattr(capture.local,'frame',None)
                result=None;exception=None
                try:
                    result=original(node,stamp,epoch,*args,**kwargs);return result
                except BaseException as exc:exception=exc;raise
                finally:
                    if ctx is not None and ctx['node'] is node:
                        capture.diagnostic('actual_feedback_return',lambda:capture.enqueue('feedback',dict(
                            frame_index=ctx['frame_index'],source_ns=stamp,epoch_ns=epoch,actual_return=result,
                            actual_exception=None if exception is None else dict(type=type(exception).__name__,message=str(exception)))))
            return call
        self.patch(cls,'_rgb_bracketed_feedback',feedback_wrapper)

        def transform_wrapper(original):
            @functools.wraps(original)
            def call(message,*args,**kwargs):
                ctx=getattr(capture.local,'frame',None);result=None;exception=None
                try:
                    result=original(message,*args,**kwargs);return result
                except BaseException as exc:exception=exc;raise
                finally:
                    if ctx is not None:
                        capture.diagnostic('actual_transform_return',lambda:capture.enqueue('transform',dict(
                            frame_index=ctx['frame_index'],source_ns=ctx['source_ns'],actual_transform_message=_message(message),actual_return=result,
                            actual_exception=None if exception is None else dict(type=type(exception).__name__,message=str(exception)))))
            return call
        self.patch(self.module,'transform_matrix',transform_wrapper)

        def observe_wrapper(original):
            @functools.wraps(original)
            def call(confirmation,result,rgb,depth,intrinsics,transform,source_ns,*args,**kwargs):
                ctx=getattr(capture.local,'frame',None)
                if ctx is not None and ctx['confirmation'] is confirmation and ctx['source_ns']==source_ns:
                    capture.diagnostic('observe_inputs',lambda:capture.enqueue('observe',dict(
                        frame_index=ctx['frame_index'],source_ns=source_ns,rgb=rgb,depth=depth,
                        intrinsics=intrinsics,transform=transform,segmentation=result,anchor=confirmation.anchor,
                        last=confirmation.last,plane=confirmation.plane,config=confirmation.config,
                        histogram=confirmation.histogram,contour=confirmation.contour,
                        rgb_valid=kwargs.get('rgb_valid'),appearance_deadline_monotonic=kwargs.get('appearance_deadline_monotonic'),
                        reference=_reference(confirmation.appearance_reference))))
                returned=None;exception=None
                try:
                    returned=original(confirmation,result,rgb,depth,intrinsics,transform,source_ns,*args,**kwargs);return returned
                except BaseException as exc:exception=exc;raise
                finally:
                    if ctx is not None and ctx['confirmation'] is confirmation:
                        capture.diagnostic('observe_return',lambda:capture.enqueue('observe_return',dict(
                            frame_index=ctx['frame_index'],source_ns=source_ns,
                            confirmed=(returned[0] if isinstance(returned,tuple) and len(returned)==4 else None),
                            returned_candidate=(returned[1] if isinstance(returned,tuple) and len(returned)==4 else None),
                            actual_evidence=(returned[3] if isinstance(returned,tuple) and len(returned)==4 else None),
                            actual_exception=None if exception is None else dict(type=type(exception).__name__,message=str(exception)))))
            return call
        self.patch(self.module.ObservationArrivalConfirmation,'observe',observe_wrapper)

        def appearance_wrapper(original):
            @functools.wraps(original)
            def call(rgb,mask,histogram,contour,*args,**kwargs):
                ctx=getattr(capture.local,'frame',None);context=kwargs.get('appearance_context') or {}
                enabled=ctx is not None
                if enabled:
                    ctx['appearance_calls']+=1
                    if ctx['appearance_calls']>MAX_APPEARANCE_CALLS:
                        with capture.lock:capture.dropped+=1
                        capture.error('appearance_count',ValueError('capture per-frame appearance call limit'))
                        enabled=False
                if enabled:capture.diagnostic('appearance_inputs',lambda:capture.enqueue('appearance_input',dict(
                    frame_index=ctx['frame_index'],source_ns=ctx['source_ns'],rgb=rgb,mask=mask,
                    histogram=histogram,contour=contour,rgb_valid=kwargs.get('rgb_valid'),
                    actual_context_source_ns=context.get('source_ns'),
                    deadline_monotonic=context.get('deadline_monotonic'),reference=_reference(context.get('reference')))))
                exception=None;result=None
                try:
                    result=original(rgb,mask,histogram,contour,*args,**kwargs);return result
                except BaseException as exc:exception=exc;raise
                finally:
                    if enabled:capture.diagnostic('appearance_return',lambda:capture.enqueue('appearance_return',dict(
                        frame_index=ctx['frame_index'],source_ns=ctx['source_ns'],actual_return=result,
                        actual_exception=None if exception is None else dict(type=type(exception).__name__,message=str(exception)),
                        actual_reference_after=_reference(context.get('reference')))))
            return call
        confirmation=importlib.import_module(self.module.ObservationArrivalConfirmation.__module__)
        fragment=importlib.import_module('alicia_grasp_modes.arrival_fragment_group')
        original=confirmation.match_observation_appearance
        if fragment.match_observation_appearance is not original:raise ValueError('arrival appearance aliases differ')
        wrapped=appearance_wrapper(original)
        for owner in (confirmation,fragment):
            self.patch(owner,'match_observation_appearance',lambda old,wrapped=wrapped:wrapped)

    def close(self):
        if self.closed:return self.final_result
        close_began=_WALL_NS();deadline=close_began+CLOSE_WAIT_BUDGET_NS
        for owner,name,original,wrapper in reversed(self.patches):
            if getattr(owner,name) is wrapper:setattr(owner,name,original)
            else:self.error('restore',ValueError('observed function owner changed'))
        # One total observer-owned budget includes sentinel enqueue and join.
        # The perception parent's original six-second deadline is unchanged.
        try:self.queue.put(None,timeout=max(0.,(deadline-_WALL_NS())/1e9))
        except BaseException as exc:self.error('close_writer',exc)
        try:self.thread.join(max(0.,(deadline-_WALL_NS())/1e9))
        except BaseException as exc:self.error('close_writer_join',exc)
        with self.lock:
            self.closed=True
            thread_alive=self.thread.is_alive()
            if thread_alive:self.error('close',ValueError('capture writer not sealed'))
            complete=not self.errors and not self.dropped and self.inflight==0 and self.freeze_inflight==0 and self.records==self.written and self.pending==0
            result=dict(schema=1,processed_arrival_frames=self.frames,
                processed_arrival_calls=self.frames,unique_source_frames=None,
                source_counter_semantics='processing calls including repeated source stamps; legacy processed_arrival_frames is the same call counter',
                enqueued_records=self.records,durable_records=self.written,inflight_frames=self.inflight,
                dropped_records=self.dropped,pending_bytes=self.pending,maximum_pending_bytes=self.max_pending,
                encoded_bytes=self.total,copy_wall_ns=self.copy_ns,copy_thread_cpu_ns=self.copy_cpu_ns,
                distinct_leases=len(self.leases),
                observed_freeze_calls=self.freeze_calls,inflight_freeze_calls=self.freeze_inflight,
                writer_thread_alive_at_seal=thread_alive,unsealed_records=max(0,self.records-self.written),
                observer_close_wait_budget_sec=CLOSE_WAIT_BUDGET_NS/1e9,
                observer_close_wait_wall_ns=_WALL_NS()-close_began,
                summary_is_frozen_snapshot=True,
                writer_wall_ns=self.write_ns,errors=list(self.errors),complete=complete,receipts=list(self.receipts),
                durable_bytes=self.durable_bytes,unique_arrays=len(self.array_cache),array_reuses=self.array_reuses,
                clock_domain='actual host perf_counter_ns/thread_time_ns',
                original_algorithm_calls_not_repeated=True,features_tf_feedback_not_queried_by_observer=True,
                complete_common_measured_face_replay_supported=False,motion_authorized=False,hardware_connected=False)
            receipt=self.diagnostic('seal',lambda:write_new(self.output/'results.json',result))
            if receipt is None:result.update(complete=False,errors=list(self.errors))
            self.final_result=result
            return result

    def observe_publication(self,topic,raw,description):
        """Optional existing publisher tap; receives its actual serialized bytes."""
        if topic==self.module.MEASUREMENT_ACK_TOPIC:
            self.diagnostic('actual_ack_wire',lambda:self.enqueue('ack_publication',dict(
                topic=topic,wire_bytes=raw,description=description,observed_wall_ns=_WALL_NS())))


def install(module,output,*,enabled=False):
    if enabled is not True:
        if enabled is not False:raise ValueError('capture enabled must be explicit bool')
        return None
    return ArrivalCapture(module,output)
