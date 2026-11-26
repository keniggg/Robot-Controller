"""Generate the review-only V1.2 source derivative from exact input files."""

import difflib
import hashlib
from pathlib import Path


SOURCE_SHA256 = {
    'a_physics_run.py': 'fa9339af031b09030e44716b21c1725dff2ea27bc503ec31ef8ee485ed0fd014',
    'a_physics_worker.py': 'c4781cf057538c02ed3b8c16442580b574c0cd2c0659cb0fb4a22fb61e506850',
    'pipelined_rgbd.py': 'adac319f00c3a1a09bdae61b9b28f8f6d0be75837834192b96135185d0e91d73',
    'render_channel.py': 'b5b2388de088fd3e775fc702f49cbb615d92074121959b65069ce63a6834ed22',
    'render_broker.py': '8b20fc18a93641208e5f04fbd6893d9ce32acaf458d1223378ce8ac147fcdd3e',
}


EDITS = {
    'a_physics_run.py': (
        ('''import argparse
''', '''import argparse
import atexit
'''),
        ('''from .finalization_watchdog import closing_reserve
''', '''from .finalization_watchdog import closing_reserve
from .v12_observation_candidate import runtime as v12_observation
'''),
        ('''    def event(name,**fields):events.write(json.dumps(dict(event=name,utc_ns=time.time_ns(),monotonic_ns=time.monotonic_ns(),**fields))+'\\n')
    event('orchestrator_started',run_id=run_id)
''', '''    def event(name,**fields):
        row=dict(event=name,utc_ns=time.time_ns(),monotonic_ns=time.monotonic_ns(),**fields)
        events.write(json.dumps(row)+'\\n')
        return row
    launch=event('orchestrator_started',run_id=run_id)
'''),
        ('''    timings={};stop_requested_at=None;interrupt_at=None;sealing_watchdog=None
    with (args.output/'isolation_supervisor.log').open('x') as log:
''', '''    timings={};stop_requested_at=None;interrupt_at=None;sealing_watchdog=None
    observation_preflight=v12_observation.preflight(args.output,args.render_session,
        args.gpu_inference_channel,run_id,launch_ns=launch['monotonic_ns'])
    atexit.register(observation_preflight.seal)
    with (args.output/'isolation_supervisor.log').open('x') as log:
'''),
        ('''    event('orchestrator_finished',status=status);events.close();lock.close()
''', '''    event('orchestrator_finished',status=status);events.close();lock.close()
    observation_preflight.seal()
    atexit.unregister(observation_preflight.seal)
'''),
    ),
    'a_physics_worker.py': (
        ('''import argparse
''', '''import argparse
import atexit
'''),
        ('''from .finalization_watchdog import closing_reserve
''', '''from .finalization_watchdog import closing_reserve
from .v12_observation_candidate import runtime as v12_observation
'''),
        ('''        import atexit
        atexit.register(component.close)
''', '''        atexit.register(component.close)
'''),
        ('''    sensor_hz=sensor_capture_hz(parameters,time_scale=args.time_scale,diagnostic_hz=args.diagnostic_rgbd_hz)
''', '''    sensor_hz=sensor_capture_hz(parameters,time_scale=args.time_scale,diagnostic_hz=args.diagnostic_rgbd_hz)
    observation_owner=v12_observation.owner(output,args.render_session,args.gpu_inference_channel,
        sensor_hz,float(model.opt.timestep),args.round_sim_sec,args.run_id)
    atexit.register(observation_owner.seal)
'''),
        ('''    event('physics_started',configuration=reference(output/'configuration_criteria.json'))
''', '''    observation_owner.ready(release,graph,camera)
    event('physics_started',configuration=reference(output/'configuration_criteria.json'))
'''),
        ('''                costs.append(cost);total_steps+=1;simulated+=float(data.time)-before
''', '''                costs.append(cost);total_steps+=1;simulated+=float(data.time)-before
                observation_owner.step(total_steps,float(data.time),cycle)
'''),
        ('''            if termination!='completed' or cycle+1>=args.rounds:
                publish_stepping_finished(output,dict(kind='mujoco_physical_stepping_finished',
''', '''            if termination!='completed' or cycle+1>=args.rounds:
                observation_owner.finish(total_steps,float(data.time),cycle,termination)
                publish_stepping_finished(output,dict(kind='mujoco_physical_stepping_finished',
'''),
        ('''    event('physics_finished',total_physical_steps=total_steps);all_events.close()
    return exit_code
''', '''    event('physics_finished',total_physical_steps=total_steps);all_events.close()
    observation_owner.seal()
    atexit.unregister(observation_owner.seal)
    return exit_code
'''),
    ),
    'pipelined_rgbd.py': (
        ('''import time
''', '''import time

from .v12_observation_candidate import runtime as v12_observation
'''),
        ('''            record.update(validated=False, error=self.failure)
            raise
''', '''            record.update(validated=False, error=self.failure)
            v12_observation.pipeline_failure(self.backend.output,record,exc)
            raise
'''),
        ('''        self.owner_sim_time = float(data.time)
        if self.pending is not None and self.pending[0].done():
            self._collect()
''', '''        self.owner_sim_time = float(data.time)
        observation_due = force or cycle != self.last_cycle or data.time+1e-12 >= self.next_time
        if observation_due:
            v12_observation.pipeline_due(self.backend.output,cycle,self.owner_sim_time,self.pending is not None)
        if self.pending is not None and self.pending[0].done():
            try:
                self._collect()
            except BaseException as exc:
                if observation_due:
                    v12_observation.pipeline_unpublished(self.backend.output,cycle,self.owner_sim_time,exc)
                raise
'''),
        ('''        self._collect()
        began = time.monotonic_ns()
        tick = time.perf_counter_ns()
        mj, np = self.c['mj'], self.c['np']
        state = np.empty(self.c['manifest']['state_size'])
        mj.mj_getState(self.c['model'], data, state, self.c['spec'])
        self.freeze_ns += time.perf_counter_ns()-tick
        record = dict(frame_index=self.submitted, cycle=cycle, sequence=sequence,
                      simulation_time_sec=float(data.time), capture_monotonic_ns=began,
                      stamp_ns=self.backend.epoch_ns+round(float(data.time)*1e9),
                      state_sha256=hashlib.sha256(state.tobytes()).hexdigest())
        state.setflags(write=False)
        self.pending = (self.pool.submit(self._render, state, cycle, sequence, began), record)
''', '''        try:
            self._collect()
            began = time.monotonic_ns()
            tick = time.perf_counter_ns()
            mj, np = self.c['mj'], self.c['np']
            state = np.empty(self.c['manifest']['state_size'])
            mj.mj_getState(self.c['model'], data, state, self.c['spec'])
            self.freeze_ns += time.perf_counter_ns()-tick
            record = dict(frame_index=self.submitted, cycle=cycle, sequence=sequence,
                          simulation_time_sec=float(data.time), capture_monotonic_ns=began,
                          stamp_ns=self.backend.epoch_ns+round(float(data.time)*1e9),
                          state_sha256=hashlib.sha256(state.tobytes()).hexdigest())
            state.setflags(write=False)
            self.pending = (self.pool.submit(self._render, state, cycle, sequence, began), record)
        except BaseException as exc:
            v12_observation.pipeline_unpublished(self.backend.output,cycle,self.owner_sim_time,exc)
            raise
        v12_observation.pipeline_bind(self.backend.output,record)
'''),
    ),
    'render_channel.py': (
        ('''from .render_spool import publish, flush as durable_flush
''', '''from .render_spool import publish, flush as durable_flush
from .v12_observation_candidate import runtime as v12_observation
'''),
        ('''        self.renderer_name = 'Windows RTX 4070 (awaiting actual frame)'
''', '''        self.renderer_name = 'Windows RTX 4070 (awaiting actual frame)'
        self.v12_observer = v12_observation.consumer(self.output,self.session,context['manifest']['run_id'])
'''),
        ('''        path = self.root/('%06d' % frame_index); path.mkdir()
        try:
''', '''        path = self.root/('%06d' % frame_index); path.mkdir()
        job = None
        try:
'''),
        ('''                deadline_monotonic_ns=began+round(capture_budget_sec(self.session, frame_index)*10**9))
            if time.monotonic_ns() >= job['deadline_monotonic_ns']:
''', '''                deadline_monotonic_ns=began+round(capture_budget_sec(self.session, frame_index)*10**9))
            self.v12_observer.state_ready(now,job)
            if time.monotonic_ns() >= job['deadline_monotonic_ns']:
'''),
        ('''            identity(job); publish(path/'request.json', job)
''', '''            identity(job); publish(path/'request.json', job)
            self.v12_observer.published(job)
'''),
        ('''                    self.count += 1
                    return rgb, depth
''', '''                    self.count += 1
                    self.v12_observer.validated(received,job,reply)
                    return rgb, depth
'''),
        ('''        except BaseException as exc:
            self.failure = type(exc).__name__+': '+str(exc)
''', '''        except BaseException as exc:
            if job is None:
                job = dict(session_id=self.session['session_id'],run_id=self.c['manifest']['run_id'],
                    cycle=cycle,sequence=sequence,frame_index=frame_index,created_monotonic_ns=began)
                self.v12_observer.state_ready(now,job)
            self.v12_observer.failed(job,exc)
            self.failure = type(exc).__name__+': '+str(exc)
'''),
        ('''                    except OSError:pass
                raise
            self.durability['wall_sec'] = time.monotonic()-began
''', '''                    except OSError:pass
                self.v12_observer.seal()
                raise
            self.durability['wall_sec'] = time.monotonic()-began
            self.v12_observer.seal()
'''),
    ),
    'render_broker.py': (
        ('''from .render_http_trace import HttpPhaseTrace, traced_call
''', '''from .render_http_trace import HttpPhaseTrace, traced_call
from .v12_observation_candidate import runtime as v12_observation
'''),
        ('''        atom(self.output/'worker_status.json', dict(status='waiting_for_worker', session_id=session['session_id']))
''', '''        atom(self.output/'worker_status.json', dict(status='waiting_for_worker', session_id=session['session_id']))
        self.v12_observer = v12_observation.broker(self.output,self.session)
'''),
        ('''    def result(self, worker_id, reply, failure=False, transport_timing=None):
''', '''    def result(self, worker_id, reply, failure=False, transport_timing=None, *, receive_ns=None):
'''),
        ('''            validation_started = time.monotonic_ns()
            if failure:
''', '''            if receive_ns is not None and not failure:
                self.v12_observer.returned(reply,receive_ns)
            validation_started = time.monotonic_ns()
            if failure:
'''),
        ('''                self.emit('late_result_rejected', **identity(job))
                return dict(accepted=False, reason='original_deadline_or_cancellation')
''', '''                self.emit('late_result_rejected', **identity(job))
                self.v12_observer.invalid('/result',now,'original_deadline_or_cancellation')
                return dict(accepted=False, reason='original_deadline_or_cancellation')
'''),
        ('''                    self.emit('consumer_ack_rejected', **identity(job), reason=str(exc))
                    return dict(accepted=False, reason='consumer_validation_or_original_deadline')
''', '''                    self.emit('consumer_ack_rejected', **identity(job), reason=str(exc))
                    self.v12_observer.invalid('/result',None,exc)
                    return dict(accepted=False, reason='consumer_validation_or_original_deadline')
'''),
        ('''            if failure: self.failed = True
            return dict(accepted=not failure)
''', '''            if failure: self.failed = True
            else:
                # This is the original consumer receipt check, before HTTP egress.
                self.v12_observer.ack(job,acknowledged)
            return dict(accepted=not failure)
'''),
        ('''def handler_type(store, session, access, descriptor, archive, stop, trace):
''', '''def handler_type(store, session, access, descriptor, archive, stop, trace, *, observe_receive=False):
'''),
        ('''        def dispatch(self):
            self.phase_trace = None
''', '''        def dispatch(self):
            self.phase_trace = None
            received = None
            observed_result = False
'''),
        ('''                self.phase_trace = trace.request(self.path, store.current)
''', '''                observed_result = observe_receive and self.command == 'POST' and self.path == '/result'
                self.phase_trace = trace.request(self.path, store.current)
'''),
        ('''                        self.close_connection = True; self.reply(dict(error='bounded body required'), 413); return
''', '''                        if observed_result:
                            store.v12_observer.invalid(self.path,None,'bounded body required')
                        self.close_connection = True; self.reply(dict(error='bounded body required'), 413); return
'''),
        ('''                                           json_parse_sec=(parsed-received)/1e9, body_bytes=size))))
''', '''                                           json_parse_sec=(parsed-received)/1e9, body_bytes=size),
                                       **({'receive_ns': received} if observe_receive else {}))))
'''),
        ('''            except (ValueError, KeyError, TypeError, OSError) as exc:
                if self.phase_trace is not None: self.phase_trace.exception(exc)
''', '''            except (ValueError, KeyError, TypeError, OSError) as exc:
                if self.phase_trace is not None: self.phase_trace.exception(exc)
                if observed_result:
                    store.v12_observer.invalid(self.path,received,exc)
'''),
        ('''    Handler = handler_type(store, session, access, descriptor, archive, stop, trace)
''', '''    Handler = handler_type(store, session, access, descriptor, archive, stop, trace, observe_receive=True)
'''),
        ('''    finally:
        try: store.close()
        finally: trace.close()
''', '''    finally:
        try: store.close()
        finally:
            try: trace.close()
            finally: store.v12_observer.seal()
'''),
    ),
}


def _source_pairs(simulation_directory):
    directory = Path(simulation_directory)
    originals = {}
    for name, digest in SOURCE_SHA256.items():
        raw = (directory / name).read_bytes()
        if hashlib.sha256(raw).hexdigest() != digest:
            raise ValueError(f'V1.2 review source SHA256 differs for {name}')
        originals[name] = raw.decode('utf-8')

    pairs = {}
    for name, original in originals.items():
        candidate = original
        for index, (anchor, replacement) in enumerate(EDITS[name], 1):
            if candidate.count(anchor) != 1:
                raise ValueError(f'V1.2 review anchor {index} is ambiguous or absent in {name}')
            candidate = candidate.replace(anchor, replacement, 1)
        pairs[name] = (original, candidate)
    return pairs


def transformed_sources(simulation_directory):
    """Return post-patch source text in memory for defensive offline review."""
    return {name: after for name, (_, after) in _source_pairs(simulation_directory).items()}


def unified_diff(simulation_directory):
    """Return a patch for review without reading or writing experiment data."""
    rows = []
    for name, (before, after) in _source_pairs(simulation_directory).items():
        path = f'simulation_validation/{name}'
        rows.extend(difflib.unified_diff(before.splitlines(keepends=True), after.splitlines(keepends=True),
                                         fromfile=f'a/{path}', tofile=f'b/{path}'))
    return ''.join(rows)


if __name__ == '__main__':
    print(unified_diff(Path(__file__).resolve().parents[1]), end='')
