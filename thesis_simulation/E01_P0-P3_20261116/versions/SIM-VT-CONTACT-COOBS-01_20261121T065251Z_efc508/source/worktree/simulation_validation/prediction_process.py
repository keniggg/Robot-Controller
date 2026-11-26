"""Dedicated request-derived MuJoCo predictor; no live world state or sockets.

The parent owns qualification and the original HTTP client's deadline. This
worker reuses ADynamicTwinEvaluator unchanged and returns its actual response.
The absolute monotonic deadline includes pipe transmission. Cleanup time never
extends computation or turns a late response into an accepted prediction.
"""
import json
import os
from pathlib import Path
import queue
import subprocess
import sys
import threading
import time
import traceback

from .evidence import checked_path, reference, write_new
from .node_pipe import OrderedWriter, read_frame


# Loading verifies the archived physical traces before any request or live step.
# Keep this inside the 120s graph initialization budget; evaluate() continues to
# use the unchanged, separately supplied absolute prediction deadline.
STARTUP_TIMEOUT_SEC = 60.


def wait_startup(owner, *, timeout_sec=STARTUP_TIMEOUT_SEC, clock=time.monotonic):
    """Bound model/qualification loading separately from each request deadline."""
    began=clock();deadline=began+timeout_sec
    while True:
        if owner.failure or owner.writer.failure or owner.process.poll() is not None:
            raise RuntimeError('prediction worker startup failed: '+str(
                owner.failure or owner.writer.failure or owner.process.returncode))
        remaining=deadline-clock()
        if remaining<=0.:
            raise TimeoutError('prediction worker startup exceeded %.1f seconds'%timeout_sec)
        try:row=owner.responses.get(timeout=min(.05,remaining))
        except queue.Empty:continue
        if clock()>deadline:
            raise TimeoutError('prediction worker readiness arrived after startup deadline')
        if row.get('kind')!='ready' or row.get('binding')!=owner.binding:
            raise ValueError('prediction worker startup binding mismatch: '+str(row))
        return dict(ready=True,wall_sec=clock()-began,timeout_sec=timeout_sec,
            scope='model and qualification loading before any prediction request',
            prediction_request_deadline_changed=False)


class PredictionProcess:
    def __init__(self,evaluator,output):
        self.output=Path(output);self.output.mkdir();self.binding=evaluator.binding
        self.closed=False;self.failure=None;self.counter=0;self.lock=threading.Lock()
        self.responses=queue.Queue(maxsize=2);self.sequence=0
        config=self.output/'configuration.json'
        from .closure_phase import SCOPE
        phase=getattr(evaluator,'evaluation_scope',None)==SCOPE
        self.closure_phase=phase
        write_new(config,dict(scene_manifest=evaluator.manifest_ref,parameter_record=evaluator.parameter_ref,
            binding=evaluator.binding,
            parent_qualification=evaluator.phase_qualification_ref if phase else evaluator.qualification_ref,
            parent_qualified=bool(evaluator.phase_qualified if phase else evaluator.qualified_for_gate),
            evaluation_scope=SCOPE if phase else 'original_full_protocol',hardware_connected=False))
        self.stderr=(self.output/'stderr.log').open('xb')
        self.process=subprocess.Popen([sys.executable,'-B','-s','-m',__name__,str(config)],
            stdin=subprocess.PIPE,stdout=subprocess.PIPE,stderr=self.stderr,bufsize=0,close_fds=True,
            # The parent renders the virtual sensor with EGL. A fresh pure
            # physics worker must not inherit that OpenGL initialization path.
            env=dict(os.environ,MUJOCO_GL='disable'))
        self.writer=OrderedWriter(self.process.stdin)
        self.reader=threading.Thread(target=self._read,name='isolated-prediction-reader',daemon=True)
        self.reader.start()
        try:
            write_new(self.output/'startup_readiness.json',wait_startup(self))
        except BaseException as exc:
            write_new(self.output/'startup_error.json',dict(error=repr(exc),
                timeout_sec=STARTUP_TIMEOUT_SEC,prediction_requests=0))
            self.close();raise

    def _read(self):
        try:
            while True:
                row,payload=read_frame(self.process.stdout)
                if payload or row['wire_sequence']!=self.sequence+1:
                    raise ValueError('prediction worker frame sequence/payload mismatch')
                self.sequence=row['wire_sequence'];self.responses.put_nowait(row)
                if row.get('kind')=='stopped':return
        except BaseException as exc:
            if not self.closed:self.failure=repr(exc)

    def evaluate(self,payload,*,now_sec,timeout_sec,output,cancel_requested,
                 task_clock=None,resource_deadline_ns=None,source_deadline_ns=None):
        if not self.lock.acquire(blocking=False):raise RuntimeError('isolated predictor already busy')
        began=time.monotonic();deadline=began+timeout_sec;cancel=None;cancelled=False
        channel=None
        try:
            self.counter+=1;index=self.counter
            output=Path(output)
            if output.parent.resolve()!=self.output.parent.resolve() or output.exists():
                raise ValueError('prediction output must be new and owned by this boundary')
            request=self.output/('request_%03d.json'%index)
            cancel=self.output/('cancel_%03d.json'%index)
            clock_request={}
            if task_clock is not None:
                from .prediction_clock import Publisher,RESOURCE_LIMIT_SEC
                if not self.closure_phase or resource_deadline_ns is None or source_deadline_ns is None:
                    raise ValueError('physical prediction deadline requires explicit isolated closure phase')
                if not 0 < resource_deadline_ns-time.monotonic_ns() <= round(RESOURCE_LIMIT_SEC*1e9):
                    raise ValueError('finite independent prediction resource deadline required')
                channel=Publisher(self.output/('clock_%03d'%index),task_clock,timeout_sec,
                                  resource_deadline_ns,payload,source_deadline_ns)
                deadline=resource_deadline_ns/1e9
                clock_request=dict(task_budget=channel.ref,timeout_sec=channel.contract['timeout_sec'])
            elif resource_deadline_ns is not None or source_deadline_ns is not None:
                raise ValueError('resource override requires physical application deadline')
            write_new(request,dict(payload=payload,now_sec=now_sec,deadline_monotonic=deadline,
                output=str(output),cancel_path=str(cancel),index=index,**clock_request))
            self.writer.send(dict(kind='evaluate',request=reference(request),index=index))
            while True:
                if self.failure or self.writer.failure or self.process.poll() is not None:
                    raise RuntimeError('prediction worker failed: '+str(self.failure or self.writer.failure or self.process.returncode))
                source_expired=False
                if channel:
                    sample=channel.publish()
                    source_expired=sample['source_ns']>=channel.contract['source_deadline_ns']
                if not cancelled and (cancel_requested() or source_expired or time.monotonic()>=deadline):
                    reason=('source_shutdown' if cancel_requested() else
                            'physical_application_deadline' if source_expired else
                            'real_resource_watchdog' if channel else 'original_client_deadline')
                    write_new(cancel,dict(index=index,reason=reason))
                    cancelled=True
                try:row=self.responses.get(timeout=.02)
                except queue.Empty:
                    if time.monotonic()>deadline+2.:
                        raise TimeoutError('prediction worker did not finish bounded deadline cleanup')
                    continue
                if row.get('kind')!='result' or row.get('index')!=index or row.get('binding')!=self.binding:
                    raise RuntimeError('prediction worker response binding mismatch: '+str(row))
                result=json.loads(checked_path(row['response']).read_bytes())
                if channel and result.get('phase_ok'):
                    sample=channel.publish()
                    if (sample['source_ns']>=channel.contract['source_deadline_ns']
                            or time.monotonic()>=deadline):
                        raise TimeoutError('prediction reply exceeded application or resource deadline')
                return result
        finally:
            if channel:channel.close()
            self.lock.release()

    def close(self):
        if self.closed:return
        self.closed=True;error=None
        try:
            if self.process.poll() is None:
                self.writer.send(dict(kind='stop'));self.writer.close()
                self.process.wait(timeout=5.)
        except BaseException as exc:
            error=repr(exc)
            if self.process.poll() is None:self.process.kill();self.process.wait()
        finally:
            self.reader.join(2.)
            self.process.stdin.close();self.process.stdout.close();self.stderr.close()
            write_new(self.output/'parent_results.json',dict(requests=self.counter,returncode=self.process.returncode,
                failure=self.failure,shutdown_error=error,writer=self.writer.metrics(),hardware_connected=False))


def child_main(configuration):
    if os.environ.get('INTEGRATED_SANDBOX')!='1':raise RuntimeError('kernel isolation required')
    config=Path(configuration);settings=json.loads(config.read_bytes())
    from .process_affinity import apply_role
    apply_role('prediction',config.parent)
    writer=OrderedWriter(sys.stdout.buffer);sys.stdout=sys.stderr
    from .a_twin_evaluator import ADynamicTwinEvaluator
    error=None;received=0;count=0
    try:
        from .closure_phase import SCOPE,evaluator_class
        if settings.get('evaluation_scope')==SCOPE:
            owner=evaluator_class()(scene_manifest=settings['scene_manifest'],parameter_record=settings['parameter_record'],
                qualification_record=settings['parent_qualification'])
            if not owner.phase_qualified:raise ValueError('child phase qualification failed')
        elif settings.get('evaluation_scope','original_full_protocol')=='original_full_protocol':
            owner=ADynamicTwinEvaluator(scene_manifest=settings['scene_manifest'],parameter_record=settings['parameter_record'])
        else:raise ValueError('unknown prediction scope')
        if settings.get('parent_qualified') is not True or owner.binding!=settings['binding']:
            raise ValueError('parent qualification/worker binding disagreement')
        write_new(config.parent/'runtime.json',dict(pid=os.getpid(),mujoco_gl=os.environ.get('MUJOCO_GL'),
            mujoco_version=owner.mj.__version__,binding=owner.binding,
            net_namespace=os.readlink('/proc/self/ns/net'),hardware_connected=False,rendering=False))
        writer.send(dict(kind='ready',binding=owner.binding))
        while True:
            row,raw=read_frame(sys.stdin.buffer)
            if raw or row['wire_sequence']!=received+1:raise ValueError('parent predictor sequence mismatch')
            received=row['wire_sequence']
            if row['kind']=='stop':break
            if row['kind']!='evaluate':raise ValueError('unknown predictor pipe operation')
            request=json.loads(checked_path(row['request']).read_bytes());count+=1
            if request['index']!=count or row['index']!=count:raise ValueError('prediction request identity mismatch')
            output=Path(request['output']);cancel=Path(request['cancel_path'])
            if output.parent.resolve()!=config.parent.parent.resolve() or cancel.parent.resolve()!=config.parent.resolve():
                raise ValueError('prediction artifact escaped boundary')
            remaining=request['deadline_monotonic']-time.monotonic();budget_args={}
            if remaining<=0.:raise TimeoutError('request deadline expired before worker admission')
            if request.get('task_budget') is not None:
                from .prediction_clock import Reader
                budget=Reader(request['task_budget'])
                if (settings.get('evaluation_scope')!=SCOPE
                        or budget.path.parent.resolve()!=config.parent/('clock_%03d'%count)):
                    raise ValueError('physical prediction clock escaped its request owner')
                remaining=request['timeout_sec'];budget_args=dict(task_budget=budget)
            response=owner.evaluate(request['payload'],now_sec=request['now_sec'],timeout_sec=remaining,
                output=output,cancel_requested=cancel.exists,**budget_args)
            result=write_new(config.parent/('response_%03d.json'%count),response)
            writer.send(dict(kind='result',index=count,response=result,binding=owner.binding))
    except BaseException as exc:
        error=dict(error=repr(exc),traceback=traceback.format_exc())
        writer.send(dict(kind='failure',**error))
    finally:
        write_new(config.parent/'child_results.json',dict(requests=count,error=error,hardware_connected=False,
            source_clock='immutable request capture time',
            deadline_clock='explicit per-request application clock; independent actual monotonic resource watchdog',
            network_connected=False))
        writer.send(dict(kind='stopped'));writer.close()
    return 1 if error else 0


if __name__=='__main__':raise SystemExit(child_main(sys.argv[1]))
