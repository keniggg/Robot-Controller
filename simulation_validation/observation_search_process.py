"""Original bounded FK search in an isolated, sensor-input-only worker.

The parent owns the original total wall deadline, including serialization,
IPC and return decoding. The worker receives only the remaining computation
time. No world state, new measurement, source-clock advance or motion authority
crosses this boundary. This is an explicit simulation compute contrast.
"""
from functools import wraps
import inspect
import json
import math
import os
from pathlib import Path
import queue
import subprocess
import sys
import threading
import time
import traceback

from .evidence import checked_path,reference,write_new
from .node_pipe import OrderedWriter,read_frame
from .observation_search_capture import write_capture,restore_arguments,encode,decode

REPLY_RESERVE_SEC=.4


def compute_budget(deadline,now,original_max):
    if (isinstance(original_max,bool) or not math.isfinite(original_max)
            or not math.isfinite(deadline) or not math.isfinite(now)
            or not 0.<original_max<=5.):
        raise ValueError('original bounded observation deadline required')
    remaining=min(original_max,deadline-now)-REPLY_RESERVE_SEC
    if now>=deadline-REPLY_RESERVE_SEC or remaining<=0.:
        raise TimeoutError('observation search budget consumed before computation')
    return remaining


class ObservationSearchProcess:
    def __init__(self,output,robot_description,*,pixel_dedup=False,direction_rank=None):
        if os.environ.get('INTEGRATED_SANDBOX')!='1':
            raise RuntimeError('kernel isolation required')
        from alicia_grasp_modes import reachable_observation_views as module
        self.original=module.generate_reachable_observation_views
        self.function=inspect.unwrap(self.original)
        if direction_rank is not None and (type(direction_rank) is not int or not 0<=direction_rank<6):
            raise ValueError('one bounded original direction rank required')
        self.direction_rank=direction_rank
        self.output=Path(output);self.output.mkdir();self.model=robot_description
        self.closed=False;self.failure=None;self.sequence=0;self.counter=0
        self.lock=threading.Lock();self.responses=queue.Queue(maxsize=2)
        config=self.output/'configuration.json'
        write_new(config,dict(source_function=reference(inspect.getsourcefile(self.function)),
            pixel_dedup=bool(pixel_dedup),parent_total_deadline_max_sec=5.,
            request_local_fk_cache=True,
            direction_rank=direction_rank,
            reply_reserve_inside_total_sec=REPLY_RESERVE_SEC,hardware_connected=False,
            input_scope='lossless original measured search arguments; no world truth',
            original_gate_changes=False,execution_authority=False))
        self.stderr=(self.output/'stderr.log').open('xb')
        self.process=subprocess.Popen([sys.executable,'-B','-s','-m',__name__,str(config)],
            stdin=subprocess.PIPE,stdout=subprocess.PIPE,stderr=self.stderr,
            close_fds=True,bufsize=0,env=dict(os.environ,MUJOCO_GL='disable'))
        self.writer=OrderedWriter(self.process.stdin)
        self.reader=threading.Thread(target=self._read,name='observation-search-reader',daemon=True)
        self.reader.start()
        try:
            ready=self.responses.get(timeout=15.)
            if (ready.get('kind')!='ready' or ready.get('source_function')!=reference(inspect.getsourcefile(self.function))
                    or ready.get('direction_rank')!=direction_rank):
                raise RuntimeError('observation search worker did not qualify its source: '+str(ready))
        except BaseException:self.close();raise

    def _read(self):
        try:
            while True:
                row,payload=read_frame(self.process.stdout)
                if payload or row['wire_sequence']!=self.sequence+1:
                    raise ValueError('observation worker pipe sequence differs')
                self.sequence=row['wire_sequence'];self.responses.put_nowait(row)
                if row.get('kind')=='stopped':return
        except BaseException as exc:
            if not self.closed:self.failure=repr(exc)

    def search(self,**arguments):
        began=time.monotonic();original_max=arguments.get('max_seconds',5.)
        compute_budget(began+original_max,began,original_max)
        deadline=began+original_max
        if 'clock' in arguments:raise ValueError('original monotonic clock required')
        return self._request(began,original_max,deadline,arguments=arguments)

    def search_captured(self,capture,original_max,deadline):
        """Consume the pool owner's one immutable capture and shared deadline."""
        if self.direction_rank is None:
            raise RuntimeError('shared capture requires a directional worker')
        began=time.monotonic()
        compute_budget(deadline,began,original_max)
        if deadline>began+original_max:
            raise ValueError('shared deadline exceeds the original request lifetime')
        checked_path(capture)
        return self._request(began,original_max,deadline,capture=capture)

    def _request(self,began,original_max,deadline,*,arguments=None,capture=None):
        if self.closed or self.failure:
            raise RuntimeError('observation worker owner unavailable')
        if not self.lock.acquire(blocking=False):raise RuntimeError('observation search worker already busy')
        try:
            self.counter+=1
            if self.counter>16:raise RuntimeError('finite observation worker request limit reached')
            index=self.counter;root=self.output/('request_%02d'%index);root.mkdir()
            if capture is None:
                capture=write_capture(root,arguments,None,None,robot_description=self.model,function=self.function)
            budget=float(original_max)
            compute_budget(deadline,time.monotonic(),budget)
            self.writer.send(dict(kind='search',index=index,input=capture,
                deadline_monotonic=deadline,original_max_sec=budget))
            while True:
                if self.closed or self.failure or self.writer.failure or self.process.poll() is not None:
                    raise RuntimeError('observation search worker failed: '+str(self.failure or self.writer.failure))
                remaining=deadline-time.monotonic()
                if remaining<=0.:raise TimeoutError('original observation search total deadline exhausted')
                try:row=self.responses.get(timeout=min(.02,remaining))
                except queue.Empty:continue
                if row.get('index')!=index or row.get('kind')!='result':
                    raise RuntimeError('observation worker result identity differs: '+str(row))
                result=json.loads(checked_path(row['response']).read_bytes())
                if result['input']!=capture:raise ValueError('observation reply belongs to other inputs')
                if result.get('error'):raise RuntimeError(result['error'])
                value=decode(result['result'])
                if time.monotonic()>deadline:
                    raise TimeoutError('observation result arrived after original total deadline')
                write_new(root/'parent_receipt.json',dict(input=capture,response=row['response'],
                    total_wall_sec=time.monotonic()-began,original_total_budget_sec=budget,
                    source_stamps_modified=False,execution_authority=False))
                return value
        except BaseException as exc:
            self.failure=repr(exc)
            raise
        finally:self.lock.release()

    def install(self):
        from alicia_grasp_modes import reachable_observation_views as module
        @wraps(self.original)
        def invoke(**arguments):return self.search(**arguments)
        module.generate_reachable_observation_views=invoke
        def restore():
            if module.generate_reachable_observation_views is invoke:
                module.generate_reachable_observation_views=self.original
            self.close()
        return restore

    def close(self):
        if self.closed:return
        self.closed=True;error=None
        try:
            if self.process.poll() is None:
                self.writer.send(dict(kind='stop'));self.writer.close();self.process.wait(timeout=6.)
        except BaseException as exc:
            error=repr(exc)
            if self.process.poll() is None:self.process.kill();self.process.wait()
        finally:
            self.reader.join(1.);self.process.stdin.close();self.process.stdout.close();self.stderr.close()
            write_new(self.output/'parent_results.json',dict(requests=self.counter,
                returncode=self.process.returncode,failure=self.failure,shutdown_error=error,
                writer=self.writer.metrics(),hardware_connected=False))


def child_main(config):
    if os.environ.get('INTEGRATED_SANDBOX')!='1':raise RuntimeError('kernel isolation required')
    config=Path(config);settings=json.loads(config.read_bytes())
    from .process_affinity import apply_role
    apply_role('prediction',config.parent)
    writer=OrderedWriter(sys.stdout.buffer);sys.stdout=sys.stderr
    from alicia_grasp_modes import reachable_observation_views as module
    checked_path(settings['source_function']);module._backend()
    function=module.generate_reachable_observation_views
    if settings['pixel_dedup']:
        from .pixel_dedup_compute import observation_search
        function=observation_search()
    rank=settings.get('direction_rank')
    if rank is not None:
        from .parallel_observation_search import direction_function,direction_cpu
        budget=json.loads(os.environ['SIMULATION_EXPERIMENT_CPU_BUDGET'])
        cpu=direction_cpu(budget,rank);os.sched_setaffinity(0,[cpu])
        actual=sorted(os.sched_getaffinity(0))
        if actual!=[cpu]:raise RuntimeError('direction worker CPU assignment differs')
        function=direction_function(function,rank)
        write_new(config.parent/'direction_contract.json',dict(
            rank=rank,budget=budget,actual_cpus=actual,original=reference(module.__file__),
            only_ast_change='one disjoint original-ranked direction selector',
            all_other_source_ast_nodes_identical=True,execution_authority=False))
    writer.send(dict(kind='ready',source_function=reference(module.__file__),direction_rank=rank))
    received=0;count=0;failure=None
    try:
        while True:
            row,payload=read_frame(sys.stdin.buffer);received+=1
            if payload or row['wire_sequence']!=received:raise ValueError('observation request sequence differs')
            if row['kind']=='stop':break
            count+=1
            if row['kind']!='search' or row['index']!=count or count>16:
                raise ValueError('invalid bounded observation request')
            output=config.parent/('response_%02d'%count);output.mkdir()
            result=dict(input=row['input'],error=None)
            began=time.monotonic();cpu=time.process_time()
            try:
                args,record=restore_arguments(checked_path(row['input']))
                if record['source_function']!=settings['source_function']:
                    raise ValueError('observation function source changed')
                fk_cache=None
                if settings.get('request_local_fk_cache',False):
                    from .fk_request_cache import RequestFkCache
                    fk_cache=RequestFkCache(args['fk']);args['fk']=fk_cache
                original=args.get('max_seconds',5.)
                if original!=row['original_max_sec']:raise ValueError('source budget differs')
                args['max_seconds']=compute_budget(row['deadline_monotonic'],time.monotonic(),original)
                value=function(**args)
                result['result']=encode(value,output)
                result.update(worker_wall_sec=time.monotonic()-began,worker_cpu_sec=time.process_time()-cpu,
                    original_total_budget_sec=original,worker_computation_budget_sec=args['max_seconds'],
                    reply_ready_before_parent_deadline=time.monotonic()<=row['deadline_monotonic'],
                    source_stamps_modified=False,physics_steps=0,execution_authority=False)
                if fk_cache is not None:result['fk_cache']=fk_cache.statistics()
            except Exception as exc:result['error']=repr(exc)
            response=write_new(output/'result.json',result)
            writer.send(dict(kind='result',index=count,response=response))
    except BaseException as exc:failure=dict(error=repr(exc),traceback=traceback.format_exc())
    finally:
        write_new(config.parent/'child_results.json',dict(requests=count,failure=failure,hardware_connected=False))
        writer.send(dict(kind='stopped'));writer.close()
    return 1 if failure else 0


if __name__=='__main__':raise SystemExit(child_main(sys.argv[1]))
