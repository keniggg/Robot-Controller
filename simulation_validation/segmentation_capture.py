"""Bounded copies of actual source-call inputs, persisted only after failure.

No world data, input transformation or algorithm replacement. Copy overhead is
measured explicitly; a diagnostic run is never promoted on modified deadlines.
"""
import copy
import cProfile
import gc
import io
import pstats
from dataclasses import fields,is_dataclass
from collections import deque
from pathlib import Path
import time
import threading

from .evidence import write_new,reference,checked_path


def scheduling_snapshot():
    """Read only this worker thread; no host/process control or device I/O."""
    import os
    import resource
    began=time.perf_counter_ns()
    usage=resource.getrusage(resource.RUSAGE_THREAD)
    row=dict(native_thread_id=threading.get_native_id(),
        process_cpu_ns=time.process_time_ns(),thread_cpu_ns=time.thread_time_ns(),
        user_cpu_ns=round(usage.ru_utime*1e9),system_cpu_ns=round(usage.ru_stime*1e9),
        voluntary_context_switches=usage.ru_nvcsw,involuntary_context_switches=usage.ru_nivcsw,
        minor_faults=usage.ru_minflt,major_faults=usage.ru_majflt,
        allowed_cpus=sorted(os.sched_getaffinity(0)),schedstat_error=None)
    try:
        runtime,waiting,slices=map(int,Path('/proc/thread-self/schedstat').read_text().split())
        row.update(scheduler_runtime_ns=runtime,runqueue_wait_ns=waiting,timeslices=slices)
    except (OSError,ValueError) as exc:
        row.update(scheduler_runtime_ns=None,runqueue_wait_ns=None,timeslices=None,
                   schedstat_error=type(exc).__name__+': '+str(exc))
    row['probe_wall_ns']=time.perf_counter_ns()-began
    return row


def scheduling_delta(before,after):
    fields=('process_cpu_ns','thread_cpu_ns','user_cpu_ns','system_cpu_ns','voluntary_context_switches',
        'involuntary_context_switches','minor_faults','major_faults',
        'scheduler_runtime_ns','runqueue_wait_ns','timeslices')
    return {name:(after[name]-before[name]
        if before.get(name) is not None and after.get(name) is not None else None)
        for name in fields}


def encode(value,arrays):
    import numpy as np
    if isinstance(value,np.ndarray):
        key='array_%04d'%len(arrays);arrays[key]=value
        return dict(array=key)
    if isinstance(value,np.generic):return value.item()
    if is_dataclass(value):
        if type(value).__name__ not in ('Config','Candidate'):raise ValueError('unsupported captured dataclass')
        return dict(dataclass=type(value).__name__,fields={f.name:encode(getattr(value,f.name),arrays) for f in fields(value)})
    if isinstance(value,tuple):return dict(tuple=[encode(x,arrays) for x in value])
    if isinstance(value,list):return [encode(x,arrays) for x in value]
    if isinstance(value,dict):return dict(mapping={k:encode(v,arrays) for k,v in value.items()})
    if value is None or type(value) in (int,float,bool,str):return value
    raise TypeError('unsupported capture value '+str(type(value)))


def decode(value,arrays):
    from alicia_grasp_modes.tabletop import Config,Candidate
    if isinstance(value,list):return [decode(x,arrays) for x in value]
    if not isinstance(value,dict):return value
    if set(value)=={'array'}:return arrays[value['array']].copy()
    if set(value)=={'tuple'}:return tuple(decode(x,arrays) for x in value['tuple'])
    if set(value)=={'mapping'}:return {k:decode(v,arrays) for k,v in value['mapping'].items()}
    if set(value)=={'dataclass','fields'}:
        cls={'Config':Config,'Candidate':Candidate}[value['dataclass']]
        return cls(**{k:decode(v,arrays) for k,v in value['fields'].items()})
    raise ValueError('invalid captured input schema')


class SegmentationCapture:
    def __init__(self,module,output,clock,*,profile=False,
                 function_name='segment_with_support_fallback'):
        if function_name not in ('segment_with_support_fallback','refine_candidate'):
            raise ValueError('unsupported original perception function')
        self.function_name=function_name
        self.timing_directory=('segmentation_timing' if function_name=='segment_with_support_fallback'
                               else 'rgb_refinement_timing')
        self.original=getattr(module,function_name)
        self.module=module;self.profile=bool(profile)
        self.output=Path(output);self.clock=clock;self.recent=deque(maxlen=2)
        self.copy_ns=0;self.calls=0;self.saved=False
        self.gc_events=deque(maxlen=64);self.gc_active={}
        self.slow=deque(maxlen=3);self.call_times=deque(maxlen=4096)
        if self.profile:gc.callbacks.append(self._gc_event)
        setattr(module,function_name,self.call)

    def _gc_event(self,phase,info):
        key=(threading.get_ident(),info['generation'])
        if phase=='start':self.gc_active[key]=time.perf_counter_ns()
        elif phase=='stop':
            ended=time.perf_counter_ns();began=self.gc_active.pop(key,None)
            self.gc_events.append(dict(thread_id=key[0],generation=key[1],
                started_monotonic_ns=began,ended_monotonic_ns=ended,
                wall_sec=(ended-began)/1e9 if began is not None else None,
                collected=info['collected'],uncollectable=info['uncollectable']))

    def close(self):
        if self.profile and self._gc_event in gc.callbacks:gc.callbacks.remove(self._gc_event)
        setattr(self.module,self.function_name,self.original)
        if self.profile:
            destination=self.output.parent/self.timing_directory
            destination.mkdir();profiles=[]
            for row,profiler in self.slow:
                path=destination/('slow_%04d.pstats'%row['call'])
                profiler.dump_stats(str(path));stream=io.StringIO()
                pstats.Stats(profiler,stream=stream).sort_stats('tottime').print_stats(35)
                path.with_suffix('.txt').write_text(stream.getvalue())
                profiles.append(dict(timing=row,profile=reference(path)))
            write_new(destination/'results.json',dict(schema=1,source_calls=self.calls,
                recent_call_timings=list(self.call_times),maximum_retained_calls=4096,
                retained_slow_calls=profiles,slow_profile_threshold_sec=.5,
                recent_gc_events=list(self.gc_events),maximum_retained_gc_events=64,
                diagnostic_only=True,profile_overhead_included=True,gc_configuration_changed=False))

    def call(self,*args,**kwargs):
        import numpy as np
        began=time.perf_counter_ns();snapshot=copy.deepcopy((args,kwargs))
        copy_ns=time.perf_counter_ns()-began;self.copy_ns+=copy_ns;self.calls+=1
        row=dict(call=self.calls,source_clock_ns=self.clock(),copy_wall_ns=copy_ns,
            input_layout=[dict(argument=i,shape=list(x.shape),dtype=x.dtype.str,
                strides=list(x.strides),c_contiguous=bool(x.flags.c_contiguous),
                f_contiguous=bool(x.flags.f_contiguous),aligned=bool(x.flags.aligned),
                data_alignment_mod64=int(x.ctypes.data)%64)
                for i,x in enumerate(args) if isinstance(x,np.ndarray)])
        scheduling_before=scheduling_snapshot() if self.profile else None
        began=time.perf_counter_ns();cpu=time.thread_time_ns()
        profiler=cProfile.Profile() if self.profile else None
        row.update(profile_enabled=self.profile,started_monotonic_ns=began,
                   processing_thread_id=threading.get_ident())
        if profiler is not None:profiler.enable()
        try:return self.original(*args,**kwargs)
        except BaseException as exc:
            row['exception']=repr(exc)
            row['exception_message']=str(exc)
            row['exception_type']=type(exc).__name__
            raise
        finally:
            if profiler is not None:profiler.disable()
            row.update(wall_sec=(time.perf_counter_ns()-began)/1e9,
                       thread_cpu_sec=(time.thread_time_ns()-cpu)/1e9)
            if scheduling_before is not None:
                scheduling_after=scheduling_snapshot()
                row['scheduling']=dict(before=scheduling_before,after=scheduling_after,
                    delta=scheduling_delta(scheduling_before,scheduling_after),
                    scope='this original processing thread only; counters include probe overhead',
                    probes_outside_reported_function_wall=True)
            self.call_times.append(row)
            if profiler is not None and row['wall_sec']>=.5:self.slow.append((row,profiler))
            self.recent.append((row,snapshot,profiler))

    def save_failure(self,status):
        if self.saved:return
        # Original RGB ownership rejection deliberately withholds one frame
        # with lose=False. Preserve that actual failing call too; never invent
        # a first_loss or change the node's identity/recovery state. Match the
        # immediately preceding call in the publishing processing thread so a
        # later unrelated status cannot be attached to an old exception.
        last=self.recent[-1][0] if self.recent else {}
        withheld_rgb=(self.function_name=='refine_candidate'
            and status.get('state')=='unavailable'
            and last.get('exception_type')=='ValueError'
            and last.get('processing_thread_id')==threading.get_ident()
            and status.get('detail')=='rgb_depth_refinement_rejected: '+last.get('exception_message',''))
        if not status.get('first_loss') and not withheld_rgb:return
        trigger='first_loss' if status.get('first_loss') else 'withheld_rgb_frame'
        self.saved=True;self.output.mkdir();records=[]
        import numpy as np
        for row,snapshot,profiler in self.recent:
            arrays={};value=encode(snapshot,arrays)
            path=self.output/('input_%04d.npz'%row['call'])
            np.savez(path,**arrays)
            record=dict(timing=row,structure=value,arrays=reference(path))
            if profiler is not None:
                profile_path=self.output/('profile_%04d.pstats'%row['call'])
                profiler.dump_stats(str(profile_path));stream=io.StringIO()
                pstats.Stats(profiler,stream=stream).sort_stats('tottime').print_stats(40)
                pstats.Stats(profiler,stream=stream).sort_stats('cumulative').print_stats(40)
                profile_path.with_suffix('.txt').write_text(stream.getvalue())
                record['profile']=reference(profile_path)
            records.append(record)
        write_new(self.output/'capture.json',dict(schema=1,records=records,
            first_loss=status if status.get('first_loss') else None,
            detector_status=status,capture_trigger=trigger,
            total_copy_wall_sec=self.copy_ns/1e9,source_calls=self.calls,
            profile_enabled=self.profile,gc_events=list(self.gc_events),
            timing_scope='actual call wall and CPU include optional profiler overhead; GC configuration unchanged',
            original_function=('alicia_grasp_modes.tabletop.segment_with_support_fallback'
                if self.function_name=='segment_with_support_fallback'
                else 'alicia_grasp_modes.rgb_instance.refine_candidate'),
            effective_initial_search_policy=getattr(self.original,'_simulation_initial_roi_policy','original'),
            effective_rgb_search_policy=getattr(self.original,'_simulation_rgb_search_policy','original'),
            persisted_after_original_failure=True,original_gates_changed=False,world_truth_used=False))


def load_record(record):
    import numpy as np
    with np.load(checked_path(record['arrays']),allow_pickle=False) as archive:
        return decode(record['structure'],{k:archive[k] for k in archive.files})
