"""Offline integration checks for the generated V1.2 hook wiring."""

import atexit
from contextlib import ExitStack
from hashlib import sha256
from io import StringIO
import json
from pathlib import Path
from struct import pack
from tempfile import TemporaryDirectory
from types import SimpleNamespace
from unittest import TestCase, mock

from . import runtime
from .evidence import load_seal
from .source_patch import transformed_sources


SECOND = 1_000_000_000
STEP_NS = 2_000_000
SAMPLE_HZ = 15
EPOCH_NS = 100 * SECOND
SESSION_ID = 'render-' + '1' * 32
RUN_ID = 'mujoco-' + '2' * 32


class SyntheticClock:
    def __init__(self):
        self.now = 10 * SECOND

    def monotonic_ns(self):
        return self.now

    def monotonic(self):
        return self.now / SECOND

    def perf_counter_ns(self):
        return self.now

    def advance(self, elapsed_ns):
        self.now += elapsed_ns


class Snapshot:
    def __init__(self):
        self.time = None
        self.write = True

    def tobytes(self):
        return pack('<d', self.time)

    def setflags(self, *, write):
        self.write = write


class CaptureFuture:
    def __init__(self, state, cycle, sequence):
        self.state = state
        self.latest = dict(simulation_time_sec=state.time, frame_index=sequence,
                           cycle=cycle, sequence=sequence)
        self.on_wait = None
        self.waits = 0

    def done(self):
        return False

    def result(self):
        self.waits += 1
        if self.on_wait is not None:
            self.on_wait()
        return self.latest, None


class RuntimeHooks(TestCase):
    @classmethod
    def setUpClass(cls):
        simulation_directory = Path(__file__).resolve().parents[1]
        cls.sources = transformed_sources(simulation_directory)

    def setUp(self):
        temporary = TemporaryDirectory()
        self.addCleanup(temporary.cleanup)
        self.directory = Path(temporary.name)
        self.output = self.directory / 'physics'
        self.output.mkdir()
        self.broker_output = self.directory / 'broker'
        self.broker_output.mkdir()
        self.session = dict(schema=1, kind='isolated_windows_rgbd_render', session_id=SESSION_ID,
                            physics_output=str(self.output), max_frames=1200, lifetime_sec=120,
                            physics_owner='Ubuntu', cpu_fallback=False, purpose='complete_closure_task')
        self.render_session_path = self.directory / 'render_session.json'
        self.render_session_path.write_text(json.dumps(self.session), encoding='utf-8')
        self.clock = SyntheticClock()
        patch = mock.patch.object(runtime, 'time', self.clock)
        patch.start()
        self.addCleanup(patch.stop)
        clock_scope = dict(clock='CLOCK_MONOTONIC', boot_id='synthetic-boot', time_namespace='synthetic-time')
        patch = mock.patch.object(runtime, '_clock', return_value=clock_scope)
        patch.start()
        self.addCleanup(patch.stop)
        self.addCleanup(runtime.OWNERS.pop, self.output, None)

    def module(self, filename):
        namespace = {'__name__': 'simulation_validation._offline_v12_fixture',
                     '__package__': 'simulation_validation'}
        exec(compile(self.sources[filename], filename, 'exec'), namespace)
        namespace['time'] = self.clock
        return namespace

    def seals(self):
        seals = {}
        for path in self.directory.rglob('*.json'):
            doc = json.loads(path.read_text(encoding='utf-8'))
            if 'role' in doc and 'records' in doc:
                self.assertNotIn(doc['role'], seals)
                seals[doc['role']] = (path, load_seal(path, doc['role']))
        return seals

    def no_disk(self):
        guard = ExitStack()
        for target in ('builtins.open', 'io.open', 'os.open', 'os.fsync'):
            guard.enter_context(mock.patch(target, side_effect=AssertionError(f'hook used {target}')))
        return guard

    def pipeline(self):
        namespace = self.module('pipelined_rgbd.py')
        futures = []

        def submit(render, state, cycle, sequence, began):
            self.assertFalse(state.write)
            self.assertEqual(began, self.clock.now)
            future = CaptureFuture(state, cycle, sequence)
            futures.append(future)
            return future

        pool = SimpleNamespace(submit=submit)
        namespace['ThreadPoolExecutor'] = mock.Mock(return_value=pool)
        backend = SimpleNamespace(
            remote_renderer=object(), sample_hz=SAMPLE_HZ, epoch_ns=EPOCH_NS, output=self.output,
            c=dict(np=SimpleNamespace(empty=lambda size: Snapshot()), model=object(), spec=1,
                   manifest=dict(state_size=1), mj=SimpleNamespace(
                       mj_getState=lambda model, data, state, spec: setattr(state, 'time', data.time))))
        with mock.patch.object(Path, 'open', return_value=StringIO()):
            camera = namespace['PipelinedCamera'](backend)
        return camera, futures

    def owner(self, gpu_session_path=None):
        return runtime.owner(self.output, self.render_session_path, gpu_session_path,
                             SAMPLE_HZ, STEP_NS / SECOND, 80, RUN_ID)

    def step(self, owner, camera, step):
        self.clock.advance(STEP_NS)
        source_time = step * STEP_NS / SECOND
        owner.step(step, source_time, 0)
        camera.update(SimpleNamespace(time=source_time), 0, camera.submitted)

    def test_real_grid_crossing_waits_for_pending_frame_before_the_next_capture(self):
        owner = self.owner()
        camera, futures = self.pipeline()

        def wait_for_renderer():
            self.assertEqual(len(futures), 2)
            self.clock.advance(250_000_000)

        with self.no_disk():
            camera.update(SimpleNamespace(time=0.0), 0, 0, force=True)
            for physical_step in range(1, 35):
                self.step(owner, camera, physical_step)
            self.assertEqual(len(futures), 2)
            self.assertEqual(futures[1].state.time, 0.068)
            self.assertEqual(futures[1].waits, 0)
            # Wall time advances while the source remains on step 34.
            self.clock.advance(SECOND)
            camera.update(SimpleNamespace(time=0.068), 0, 2)
            self.assertEqual(len(futures), 2)
            self.assertEqual(futures[1].waits, 0)
            futures[1].on_wait = wait_for_renderer
            for physical_step in range(35, 68):
                self.step(owner, camera, physical_step)
            self.assertEqual(futures[1].waits, 1)
            self.assertEqual(futures[2].state.time, 0.134)
            owner.finish(67, 0.134, 0, 'completed')

        self.assertEqual(self.seals(), {})
        owner.seal()
        _, evidence = self.seals()['owner']
        due = [row for row in evidence.records if row['kind'] == 'due']
        binds = [row for row in evidence.records if row['kind'] == 'bind']
        self.assertEqual([(r['slot_index'], r['step'], r['source_ns']) for r in due],
                         [(1, 34, 68_000_000), (2, 67, 134_000_000)])
        self.assertEqual([(r['slot_index'], r['frame_index']) for r in binds], [(1, 1), (2, 2)])
        self.assertEqual(binds[1]['mono_ns'] - due[1]['mono_ns'], 250_000_000)
        self.assertEqual(binds[1]['stamp_ns'], EPOCH_NS + 134_000_000)
        self.assertEqual(binds[1]['state_sha256'], sha256(pack('<d', 0.134)).hexdigest())
        end, = [row for row in evidence.records if row['kind'] == 'end']
        self.assertEqual((end['last_slot'], end['step']), (2, 67))
        self.assertEqual((evidence.invalid, evidence.overflow), (0, 0))

    def test_original_blocking_failure_leaves_current_crossing_unpublished(self):
        owner = self.owner()
        camera, futures = self.pipeline()
        error = TimeoutError('fixture previous render failed')

        def fail_renderer():
            raise error

        with self.no_disk():
            camera.update(SimpleNamespace(time=0.0), 0, 0, force=True)
            for physical_step in range(1, 67):
                self.step(owner, camera, physical_step)
            futures[1].on_wait = fail_renderer
            with self.assertRaises(TimeoutError) as raised:
                self.step(owner, camera, 67)
            self.assertIs(raised.exception, error)
            self.assertEqual(len(futures), 2)
            owner.finish(67, 0.134, 0, 'exception')

        self.assertEqual(self.seals(), {})
        owner.seal()
        _, evidence = self.seals()['owner']
        failed, = [row for row in evidence.records if row['kind'] == 'owner_capture_failed']
        self.assertEqual(failed['frame_index'], 1)
        self.assertEqual(failed['reason'], 'TimeoutError: fixture previous render failed')
        unpublished, = [row for row in evidence.records if row['kind'] == 'unpublished']
        self.assertEqual(unpublished['slot_index'], 2)
        self.assertIn('TimeoutError', unpublished['reason'])
        self.assertEqual([r['frame_index'] for r in evidence.records if r['kind'] == 'bind'], [1])
        self.assertEqual((evidence.invalid, evidence.overflow), (0, 0))

    def startup_observations(self, *, cuda_age):
        def write(relative_path, value):
            path = self.output / relative_path
            path.parent.mkdir(parents=True, exist_ok=True)
            payload = (json.dumps(value) + '\n').encode('utf-8')
            path.write_bytes(payload)
            return sha256(payload).hexdigest()

        gpu_session_id = 'cuda-fixture'
        runtime_version = 'synthetic-cuda'
        write('gpu_session.json', dict(session_id=gpu_session_id, expected_runtime=runtime_version))
        write('gpu_worker_status.json', dict(status='ready', worker_id='fixture-cuda-worker',
              session_id=gpu_session_id, expected_runtime=runtime_version,
              received_monotonic_ns=self.clock.now - cuda_age))
        write('gpu_channel_events.jsonl', dict(event='channel_bound', session_id=gpu_session_id, run_id=RUN_ID))
        write('production_graph_process/startup_readiness.json', dict(ready=True))
        write('production_graph/configuration_criteria.json', dict(run_id=RUN_ID))
        write('sensor_process/configuration.json', dict(record_sensor_stream=True, sample_hz=SAMPLE_HZ))
        write('sensor_process/runtime.json', dict(pid=123, physical_steps=0))
        packet_hash = write('public_sensor_stream/frame_000000/sensor.json', dict(run_id=RUN_ID, stamp_ns=EPOCH_NS))
        write('public_sensor_stream/frames.jsonl', dict(frame_index=0, packet=dict(sha256=packet_hash)))
        scene_hash, model_hash = 'a' * 64, 'b' * 64
        write('render_channel/000000/consumed.json', dict(session_id=SESSION_ID,
              run_id=RUN_ID, worker_id='fixture-render-worker', frame_index=0, simulation_time_sec=0.0,
              stamp_ns=EPOCH_NS, scene_sha256=scene_hash, model_sha256=model_hash))
        write('render_channel/worker_status.json', dict(session_id=SESSION_ID,
              status='ready', worker_id='fixture-render-worker', received_monotonic_ns=self.clock.now))
        write('render_channel/binding.json', dict(session_id=SESSION_ID, run_id=RUN_ID,
              scene_sha256=scene_hash, manifest=dict(model_sha256=model_hash)))

        owner = self.owner(self.output / 'gpu_session.json')
        release = dict(run_id=RUN_ID, deadline_monotonic_ns=self.clock.now + SECOND)
        graph = SimpleNamespace(output=self.output / 'production_graph_process')
        camera = SimpleNamespace(packet=object())
        owner.ready(release, graph, camera)
        return owner

    def test_readiness_records_all_components_before_the_first_source_step(self):
        owner = self.startup_observations(cuda_age=1)
        self.clock.advance(1)
        with self.no_disk():
            owner.step(1, 0.002, 0)
        owner.seal()

        _, evidence = self.seals()['owner']
        checks = {r['component']: r['ok'] for r in evidence.records if r['kind'] == 'ready_check'}
        self.assertEqual(checks, dict(graph=True, recording=True, cuda=True, r5=True, release=True))
        ready, = [r for r in evidence.records if r['kind'] == 'ready']
        step, = [r for r in evidence.records if r['kind'] == 'step']
        self.assertLess(ready['mono_ns'], step['mono_ns'])

    def test_readiness_rejects_cuda_status_exactly_at_the_freshness_limit(self):
        owner = self.startup_observations(cuda_age=6 * SECOND)
        owner.seal()

        _, evidence = self.seals()['owner']
        checks = {r['component']: r['ok'] for r in evidence.records if r['kind'] == 'ready_check'}
        self.assertEqual(checks, dict(graph=True, recording=True, cuda=False, r5=True, release=True))
        self.assertFalse(any(r['kind'] == 'ready' for r in evidence.records))

    def joined_round(self, *, clock_change=False, worker_change=False):
        host = runtime.Host(self.directory, SESSION_ID, RUN_ID, 'host', 8)
        host.emit('launch', self.clock.now - 500_000_000)
        host.emit('preflight_check', self.clock.now-10, component='cuda', ok=True,
                  gpu_session_id='cuda-fixture',
                  worker_id='wrong-worker' if worker_change else 'fixture-cuda-worker')
        host.emit('preflight_check', self.clock.now-9, component='r5', ok=True,
                  worker_id='fixture-render-worker')
        owner = self.startup_observations(cuda_age=1)
        for step in range(1, 35):
            self.clock.advance(STEP_NS)
            owner.step(step, step * STEP_NS/SECOND, 0)
        job = self.job()
        runtime.pipeline_bind(self.output, job)
        consumer = runtime.consumer(self.output, self.session, RUN_ID)
        self.addCleanup(atexit.unregister, consumer.seal)
        broker = runtime.broker(self.broker_output, self.session)
        if clock_change:
            broker.buffer.clock = dict(broker.buffer.clock, time_namespace='different')
        pixels = '0' * 64
        self.clock.advance(10)
        consumer.state_ready(self.clock.now, job)
        self.clock.advance(10)
        consumer.published(job)
        self.clock.advance(10)
        broker.returned(dict(job, pixels_sha256=pixels), self.clock.now)
        self.clock.advance(10)
        validated = self.clock.now
        consumer.validated(validated, job, dict(pixels_sha256=pixels))
        self.clock.advance(10)
        broker.ack(job, self.clock.now)
        self.clock.advance(61 * SECOND)
        owner.finish(34, 0.068, 0, 'completed')
        for role in (host, owner, consumer, broker):
            role.seal()
        return validated, runtime.read_round(self.directory, self.broker_output)

    def test_four_seals_join_with_run_worker_clock_and_source_identity(self):
        validated, report = self.joined_round()
        self.assertEqual(report['status'], 'measured', report)
        self.assertEqual(report['t0_ns'], validated)
        self.assertEqual(report['anchor_frame'], 1)
        self.assertEqual(report['delivery_frames'], [])
        self.assertEqual(report['latency_samples'], [])
        [ack] = report['ack_observations']
        self.assertGreater(ack['observed_ns'], validated)

    def test_different_clock_scope_cannot_establish_t0(self):
        _, report = self.joined_round(clock_change=True)
        self.assertEqual(report['status'], 'insufficient_evidence')
        self.assertIsNone(report['t0_ns'])
        self.assertIn('ubuntu_monotonic_clock_scope_not_proven', report['evidence_gaps'])

    def test_different_cuda_preflight_worker_cannot_establish_t0(self):
        _, report = self.joined_round(worker_change=True)
        self.assertEqual(report['status'], 'insufficient_evidence')
        self.assertIsNone(report['t0_ns'])
        self.assertIn('readiness_identity_not_proven:cuda', report['evidence_gaps'])

    def job(self):
        return dict(session_id=SESSION_ID, run_id=RUN_ID, cycle=0, frame_index=1, sequence=7,
                    simulation_time_sec=0.068, epoch_ns=EPOCH_NS, stamp_ns=EPOCH_NS + 68_000_000,
                    scene_sha256='a' * 64, model_sha256='b' * 64, state_sha256='c' * 64,
                    created_monotonic_ns=self.clock.now,
                    deadline_monotonic_ns=self.clock.now + 2 * SECOND)

    def renderer(self, flush):
        namespace = self.module('render_channel.py')
        namespace['durable_flush'] = flush
        cls = namespace['RemoteRenderer']
        renderer = cls.__new__(cls)
        renderer.root = self.output / 'render_channel'
        renderer.root.mkdir()
        renderer.closed = False
        renderer.events = StringIO()
        renderer.metrics = mock.Mock(return_value={})
        renderer.finalization = mock.Mock()
        renderer.v12_observer = runtime.consumer(self.output, self.session, RUN_ID)
        self.addCleanup(atexit.unregister, renderer.v12_observer.seal)
        return renderer

    def test_consumer_close_connects_original_flush_and_keeps_sidecar_readable(self):
        def original_flush(root, progress):
            self.assertEqual(self.seals(), {})
            self.clock.advance(100_000_000)
            return {'files': 1}

        flush = mock.Mock(side_effect=original_flush)
        renderer = self.renderer(flush)
        broker = runtime.broker(self.broker_output, self.session)
        job = self.job()
        pixels = 'd' * 64
        reply = dict(job, pixels_sha256=pixels)
        with self.no_disk():
            self.clock.advance(100)
            renderer.v12_observer.state_ready(self.clock.now, job)
            self.clock.advance(100)
            renderer.v12_observer.published(job)
            self.clock.advance(100)
            broker.returned(reply, self.clock.now)
            self.clock.advance(100)
            validated = self.clock.now
            renderer.v12_observer.validated(validated, job, reply)
            self.clock.advance(100)
            broker.ack(job, self.clock.now)

        self.assertEqual(self.seals(), {})
        original_seal = renderer.v12_observer.seal

        def seal_after_flush():
            self.clock.advance(200_000_000)
            original_seal()

        with mock.patch.object(renderer.v12_observer, 'seal', side_effect=seal_after_flush):
            renderer.close()
        broker.seal()
        flush.assert_called_once_with(renderer.root, progress=renderer.finalization.update)
        self.assertTrue(renderer.events.closed)
        self.assertEqual(renderer.durability['files'], 1)
        self.assertAlmostEqual(renderer.durability['wall_sec'], 0.1)
        seals = self.seals()
        _, consumer_rows = seals['consumer']
        self.assertEqual([r['kind'] for r in consumer_rows.records], ['state_ready', 'published', 'validated'])
        self.assertEqual(consumer_rows.records[-1]['mono_ns'], validated)
        self.assertEqual(consumer_rows.records[-1]['pixels_sha256'], pixels)
        _, broker_rows = seals['broker']
        self.assertEqual([r['kind'] for r in broker_rows.records], ['returned', 'ack'])
        saved = {role: path.read_bytes() for role, (path, _) in seals.items()}
        renderer.close()
        broker.seal()
        flush.assert_called_once()
        self.assertEqual({role: path.read_bytes() for role, (path, _) in self.seals().items()}, saved)

    def test_consumer_seal_preserves_original_flush_error(self):
        error = OSError('fixture durable flush failed')
        with mock.patch.object(atexit, 'register') as on_exit:
            renderer = self.renderer(mock.Mock(side_effect=error))
        with self.assertRaises(OSError) as raised:
            renderer.close()
        self.assertIs(raised.exception, error)
        renderer.finalization.fail.assert_called_once_with(error)
        on_exit.assert_called_once_with(renderer.v12_observer.seal)
        on_exit.call_args.args[0]()
        self.assertIn('consumer', self.seals())
