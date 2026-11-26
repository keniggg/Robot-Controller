"""Only native loop wiring for the independent stop bench; caller owns one isolated process.
This file has no command-line launcher and never opens a ROS or device interface.
"""
import json,os,time
from pathlib import Path
from frozen import HERE
from stop_owner import Clock
from native_port import GuardFailure, require
class Boundary:
    def __init__(self,port,sink,owner,measurement,data,output):
        require(port.scope=='native' and port._owner is owner and port._sink is sink and sink._d is data,'mismatched_owners')
        require(measurement.ids==port.ids==sink._ids,'unbound_journal_or_writer_identity')
        self.port,self.sink,self.owner,self.measure,self.data=port,sink,owner,measurement,data
        self.ids=dict(port.ids);self.next_step=0;self.closed=False;self.suspended_sample=None
        self.log=(Path(output)/'native_boundaries.jsonl').open('x',encoding='utf-8')
    def clock(self):return Clock(self.next_step,round(float(self.data.time)*1.e9),time.monotonic_ns())
    def store(self,event,step):
        self.log.write(json.dumps(dict(**self.ids,step=step,wall_receipt_ns=time.monotonic_ns(),event=event),allow_nan=False)+'\n')
        self.log.flush();os.fsync(self.log.fileno())
    def request_async(self,sid):
        # Publish before waiting for snapshot/FCL/native-step lock. Simulation step at this
        # instant can be in flight, so only the publication wall clock is asserted.
        published=time.monotonic_ns()
        self.port._published.set()
        with self.port._lock:
            out=self.port.stop(sid,self.clock(),self.ids)
            self.store(dict(event="async_request_delivery",published_wall_ns=published,
                            owner_receipt=out,observed_wall_ns=time.monotonic_ns()),self.next_step)
            return out
    def once(self,stop_id=None):
        """One bounded simulation interval, with same-state observation preceding any subsequent reference."""
        if self.closed:raise GuardFailure('terminal_boundary')
        port=self.port
        with port._lock:
            step=self.next_step
            try:
                permit=self.sink.check('native',step,observe_only=True)
                # At t[k] persist the actual prior reference, control and force before any new reference.
                if self.suspended_sample is not None:
                    if port._freeze_step is None:return 'AWAITING_ACCEPTED_FREEZE'
                    sample=self.suspended_sample;self.suspended_sample=None
                else:
                    sample=self.measure.sample(self.data,self.clock(),self.owner.events[-1],forward_dynamics=True)
                    response=port.feedback(self.clock(),self.ids,sample);self.store(response,step)
                    require(response['status']!='BLOCKED','native_feedback_guard')
                if step==permit['max_steps']:
                    self.measure.ingest(self.owner.events,sample)
                    self.closed=True
                    self.store(dict(event='BUDGET_END',stop_state=self.owner.events[-1]['state']),step)
                    return 'BUDGET_END'
                if stop_id is not None and port._stop is None:self.store(port.stop(stop_id,self.clock(),self.ids),step)
                if port._stop is None and step:
                    t=port.prepare(self.clock())
                    if t is not None:
                        committed=port.commit(t,self.clock(),self.ids);self.store(committed,step)
                        require(committed['status']=='COMMITTED_NATIVE' or (committed['status']=='STOP' and port._published.is_set()),'reference_guard')
                if self.owner.events[-1]['state']=='HOLDING':
                    if step-port._freeze_step>=port.limits['stop_and_hold_max_steps']-1:
                        end=self.owner.end_hold(self.clock(),self.ids)
                        require(end['event']=='hold_end','hold_end_unqualified')
                        self.store(end,step);self.measure.ingest(self.owner.events,sample);self.closed=True
                        return 'HOLD_COMPLETE'
                self.measure.ingest(self.owner.events,sample)
                # Check disk/clock watchdog and source again at the last dispatch boundary.
                self.store(port.watchdog(self.clock()),step)
                out=port.one_interval(self.clock());self.store(out,step)
                if out['status']=='STOP' and port._published.is_set() and port._freeze_step is None:
                    # The asynchronous requester completes its receive/freeze after the outer lock is released.
                    # Do not repeat an already ingested feedback or advance time before freeze is confirmed.
                    self.suspended_sample=sample
                    return 'AWAITING_ACCEPTED_FREEZE'
                require(out['status']=='INTERVAL_CONSUMED','interval_guard')
                self.next_step+=1
                return 'ONE_INTERVAL'
            except Exception as exc:
                self.closed=True
                port._fault(str(exc),self.clock())
                raise
