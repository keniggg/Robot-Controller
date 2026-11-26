"""Bounded asynchronous process-local scheduling driven by actual physics time.

Only the physics owner advances ROS time. Waiting callbacks cannot stop it.
Wall/performance clocks retain their real meaning; ROS sleeps use physics time.
This adapter opens no sockets and supplies no service results of its own.
"""
from concurrent.futures import ThreadPoolExecutor
from types import SimpleNamespace
import sys
import threading
import time
import traceback

from .inprocess_transport import InProcessTransport
from .transport import SimulationShutdown


class AsyncTransport(InProcessTransport):
    def __init__(self,*a,minimum_delivery_delay_ns=0,task_clock_binding=None,task_clock_output=None,**kw):
        if type(minimum_delivery_delay_ns) is not int or not 0<=minimum_delivery_delay_ns<=1_000_000_000:
            raise ValueError('bounded simulation-only message latency required')
        super().__init__(*a,**kw)
        if (task_clock_binding is None)!=(task_clock_output is None):
            raise ValueError('task clock requires explicit shared binding and audit output')
        self.task_clock_binding=task_clock_binding;self.task_clock_output=task_clock_output
        self.task_clock=None
        self.minimum_delivery_delay_ns=minimum_delivery_delay_ns
        self.clock_condition=threading.Condition()
        self.background_failures=[];self.workers=[];self.pool=None
        self.timer_jobs={};self.max_pending_seen=0
        self.callback_timings=[];self.delivery_wall_ns=0
        self.shutdown_cancellations=[]

    def timer(self,duration,callback,*a,**kw):
        result=super().timer(duration,callback,*a,**kw)
        self.timers[-1]['owner']=getattr(self.owner,'name','unknown')
        return result

    def install(self):
        super().install()
        # ROS Time.now and already-imported ROS getter aliases read this cache.
        # Its object assignment is the single public source-time publication;
        # advance's internal now_ns may precede it while another thread runs.
        # Keep those original ROS functions intact and route the task clock and
        # top-level getters to the same publication, without widening checks.
        self._source_rostime=self.rospy.rostime.get_rostime
        self.rospy.get_rostime=self._source_rostime
        self.rospy.get_time=lambda:self._source_rostime().to_sec()
        original_hook=threading.excepthook
        def capture_exception(args):
            if self.record_shutdown(args.thread.name,args.exc_value):
                return
            self.background_failures.append(dict(worker=args.thread.name,
                type=args.exc_type.__name__,message=str(args.exc_value),
                source_clock_ns=self.now_ns,
                traceback=''.join(traceback.format_exception(args.exc_type,args.exc_value,args.exc_traceback))))
            original_hook(args)
        threading.excepthook=capture_exception
        self._external_saved.append((threading,'excepthook',original_hook))
        for name,value in (('sleep',self.sleep),('Rate',self.rate)):
            if name not in self._saved:self._saved[name]=getattr(self.rospy,name)
            setattr(self.rospy,name,value)
        if self.task_clock_binding is not None:
            from .task_clock import TaskClock
            self.task_clock=TaskClock(lambda:self._source_rostime().to_nsec(),self.task_clock_binding,self.task_clock_output)
        return self

    def record_shutdown(self,worker,exc):
        if self.stop_requested and isinstance(exc,SimulationShutdown):
            self.shutdown_cancellations.append(dict(worker=worker,message=str(exc),
                source_clock_ns=self.now_ns,reason='explicit_experiment_stop'))
            return True
        return False

    def bind_module_clocks(self):
        if self.task_clock is not None:
            self.task_clock.bind_loaded();return
        # Source time is simulation time; actual wall deadlines and profiling
        # must not freeze merely because a callback is waiting for new input.
        proxy=SimpleNamespace(**{n:getattr(time,n) for n in dir(time) if not n.startswith('__')})
        proxy.time=lambda:self._source_rostime().to_sec();proxy.time_ns=lambda:self._source_rostime().to_nsec()
        for name,module in list(sys.modules.items()):
            if name.startswith(('alicia_grasp_modes.','alicia_flexible_grasp.',
                                '_alicia_original_','_simulation_original_')) and getattr(module,'time',None) is time:
                self._external_saved.append((module,'time',time));module.time=proxy

    def advance(self,value,run_timers=False):
        # During ReplayTransport.install, the condition already exists.
        with self.clock_condition:
            value=int(value)
            if value<self.now_ns:raise ValueError('physics source clock cannot run backwards')
            self.now_ns=value
            self.rospy.rostime._set_rostime(self.rospy.Time(value//10**9,value%10**9))
            self.clock_condition.notify_all()

    def sleep_until(self,deadline):
        with self.clock_condition:
            while not self.stop_requested and self.now_ns<deadline:
                self.clock_condition.wait(.1)
            if self.stop_requested:raise self.rospy.ROSInterruptException('isolated simulation ended')

    def sleep(self,duration):
        seconds=duration.to_sec() if hasattr(duration,'to_sec') else float(duration)
        if seconds<0:raise ValueError('negative simulation sleep')
        self.sleep_until(self.now_ns+round(seconds*1e9))

    def rate(self,hz,reset=False):
        if float(hz)<=0:raise ValueError('positive rate required')
        bus=self;period=round(1e9/float(hz))
        class Rate:
            def __init__(self):self.next=bus.now_ns+period
            def sleep(self):
                bus.sleep_until(self.next)
                self.next=max(self.next+period,bus.now_ns+1)
        return Rate()

    def launch(self,name,callback):
        def run():
            try:callback()
            except BaseException as exc:
                if not self.record_shutdown(name,exc) and not (
                        self.stop_requested and isinstance(exc,self.rospy.ROSInterruptException)):
                    self.background_failures.append(dict(worker=name,type=type(exc).__name__,
                        message=str(exc),source_clock_ns=self.now_ns,traceback=traceback.format_exc()))
        thread=threading.Thread(target=run,name='simulation-'+name,daemon=True)
        self.workers.append(thread);thread.start();return thread

    def start_async(self):
        if self.pool is not None:raise RuntimeError('scheduler already active')
        self.pool=ThreadPoolExecutor(max_workers=4,thread_name_prefix='simulation-timer')
        def deliveries():
            while not self.stop_requested:
                self.max_pending_seen=max(self.max_pending_seen,len(self.pending))
                begin=time.perf_counter_ns();self.drain()
                self.delivery_wall_ns+=time.perf_counter_ns()-begin;time.sleep(.001)
        def timed_callback(timer,event):
            wall=time.perf_counter_ns();cpu=time.thread_time_ns()
            try:return timer['callback'](event)
            finally:self.callback_timings.append(dict(owner=timer['owner'],
                source_clock_ns=self.now_ns,wall_ns=time.perf_counter_ns()-wall,
                thread_cpu_ns=time.thread_time_ns()-cpu))
        def timers():
            while not self.stop_requested:
                for timer in list(self.timers):
                    key=id(timer);job=self.timer_jobs.get(key)
                    if job is not None and job.done():
                        job.result();self.timer_jobs.pop(key,None);job=None
                    if job is None and self.now_ns>=timer['next_ns']:
                        now=self.rospy.Time(self.now_ns//10**9,self.now_ns%10**9)
                        expected_ns=timer['next_ns']
                        expected=self.rospy.Time(expected_ns//10**9,expected_ns%10**9)
                        timer['next_ns']=self.now_ns+timer['period_ns']
                        self.timer_jobs[key]=self.pool.submit(timed_callback,timer,SimpleNamespace(
                            current_real=now,current_expected=expected,last_real=None,
                            last_expected=None,last_duration=None))
                time.sleep(.001)
        self.launch('delivery',deliveries);self.launch('timers',timers)

    def close(self, *, restore=True):
        self.stop_requested=True
        with self.clock_condition:self.clock_condition.notify_all()
        for thread in self.workers:thread.join(2.)
        if self.pool is not None:
            # Timers see rospy.is_shutdown and ROS sleep interruption. Never
            # silently leave a busy callback presented as a completed task.
            self.pool.shutdown(wait=True)
        super().close(restore=restore)
        if self.task_clock is not None:self.task_clock.close(restore=restore)
