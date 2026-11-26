"""Network-denied physics owner requests actual-state renders through a bounded spool."""
import base64
from pathlib import Path
import time

from .gpu_wire import atom, dumps, loads, sha
from .render_wire_v2 import finite, identity, pack_scene, scene_key, scene_manifest, state_bytes, validate_renderer, capture_budget_sec
from .render_decode_fast import validate_reply
from .render_spool import publish, flush as durable_flush


def load_session(path):
    path = Path(path).resolve(strict=True); s = loads(path.read_bytes())
    finite(s.get('lifetime_sec'), .001, 1800)
    if (s.get('schema') != 1 or s.get('kind') != 'isolated_windows_rgbd_render'
            or s.get('cpu_fallback') is not False or s.get('physics_owner') != 'Ubuntu'
            or s.get('purpose') not in ('historical_optical_qualification', 'complete_closure_task')
            or type(s.get('max_frames')) is not int or not 1 <= s['max_frames'] <= 6000
            or not 0 < s.get('lifetime_sec', 0) <= 1800):
        raise ValueError('explicit finite Windows render session required')
    p = Path(s['physics_output'])
    if not p.is_absolute() or p.resolve() != p or p.name != 'physics':
        raise ValueError('canonical isolated physics output required')
    capture_budget_sec(s, 0)  # Reject undeclared or out-of-scope policy before use.
    return s


def require_qualified(session, manifest):
    from .render_qualification import require_sensor_qualified
    return require_sensor_qualified(session,manifest)


class RemoteRenderer:
    """Synchronous first contrast: preserves the original sensor capture/check order.

    No GLFW/OpenGL imports, local rendering, physics mutation, time substitution,
    or retry. The original task clocks continue to run during real network delay.
    """
    def __init__(self, context, output, session_path, epoch_ns):
        self.c = context; self.output = Path(output).resolve(strict=True)
        self.session_path = Path(session_path).resolve(strict=True)
        self.session = load_session(session_path)
        if self.output != Path(self.session['physics_output']): raise ValueError('render output/session differs')
        require_qualified(self.session, context['manifest'])
        self.root = self.output/'render_channel'; self.root.mkdir()
        self.epoch_ns = epoch_ns; self.count = 0; self.failure = None; self.closed = False
        self.total_roundtrip_sec = 0.; self.remote_render_sec = 0.; self.remote_encode_sec = 0.
        self.max_roundtrip_sec = 0.
        self.warm_frames_over_original_2s = 0
        self.max_warm_roundtrip_sec = 0.
        self.durability = None
        self.finalization = None
        manifest = scene_manifest(context['manifest']); self.scene_sha256 = scene_key(manifest)
        archive = pack_scene(context['scene'], manifest)
        with (self.root/'scene.zip').open('xb') as f: f.write(archive)
        atom(self.root/'binding.json', dict(schema=1, session_id=self.session['session_id'],
            run_id=context['manifest']['run_id'], scene_sha256=self.scene_sha256,
            manifest=manifest, archive_sha256=sha(archive), archive_bytes=len(archive)))
        self.events = (self.root/'events.jsonl').open('x', buffering=1)
        self.renderer_name = 'Windows RTX 4070 (awaiting actual frame)'

    def status(self):
        # Mutable broker data belongs inside this producer output. Reading a
        # changing external file would correctly violate the input auditor.
        path = self.root/'worker_status.json'
        if self.count == 0:
            until = time.monotonic()+1.
            while not path.exists() and time.monotonic() < until: time.sleep(.002)
        s = loads(path.read_bytes())
        if (s.get('session_id') != self.session['session_id'] or s.get('status') != 'ready'
                or not 0 <= time.monotonic_ns()-s['received_monotonic_ns'] < 6_000_000_000):
            raise RuntimeError('actual Windows renderer is not freshly registered')
        return s

    def capture(self, data, cycle, sequence, frame_index, capture_monotonic_ns=None):
        if self.failure or self.closed: raise RuntimeError('render channel closed/failed; no retry')
        if self.finalization is not None:raise RuntimeError('capture after durable sealing is forbidden')
        if frame_index != self.count or frame_index >= self.session['max_frames']:
            raise ValueError('ordered finite capture stream required')
        np, mj = self.c['np'], self.c['mj']
        state = np.empty(self.c['manifest']['state_size'])
        mj.mj_getState(self.c['model'], data, state, self.c['spec'])
        raw = state_bytes(state); now = time.monotonic_ns()
        began = now if capture_monotonic_ns is None else capture_monotonic_ns
        if type(began) is not int or not 0 < began <= now:
            raise ValueError('actual source capture monotonic time required')
        path = self.root/('%06d' % frame_index); path.mkdir()
        try:
            status = self.status()
            job = dict(schema=1, kind='actual_state_rgbd_render', session_id=self.session['session_id'],
                run_id=self.c['manifest']['run_id'], model_sha256=self.c['manifest']['model_sha256'],
                scene_sha256=self.scene_sha256, state_sha256=sha(raw), frame_index=frame_index,
                sequence=sequence, cycle=cycle, stamp_ns=self.epoch_ns+round(float(data.time)*1e9),
                epoch_ns=self.epoch_ns, simulation_time_sec=float(data.time),
                state_b64=base64.b64encode(raw).decode('ascii'), state_size=len(state), state_spec=int(self.c['spec']),
                created_monotonic_ns=began,
                deadline_monotonic_ns=began+round(capture_budget_sec(self.session, frame_index)*10**9))
            if time.monotonic_ns() >= job['deadline_monotonic_ns']:
                raise TimeoutError('original capture deadline expired before render dispatch')
            identity(job); publish(path/'request.json', job)
            while time.monotonic_ns() < job['deadline_monotonic_ns']:
                if (path/'failure.json').exists():
                    raise RuntimeError('Windows render failed: '+loads((path/'failure.json').read_bytes())['error'])
                if (path/'response.json').exists():
                    decode_started = time.monotonic_ns()
                    response_raw = (path/'response.json').read_bytes()
                    reply = loads(response_raw)
                    rgb, depth = validate_reply(reply, job, status['worker_id'])
                    received = time.monotonic_ns()
                    if received >= job['deadline_monotonic_ns']:
                        raise TimeoutError('render completed after source request deadline')
                    seconds = (received-began)/1e9
                    self.total_roundtrip_sec += seconds; self.max_roundtrip_sec = max(self.max_roundtrip_sec, seconds)
                    self.remote_render_sec += reply['render_sec']; self.remote_encode_sec += reply['encode_sec']
                    if frame_index > 0:
                        self.warm_frames_over_original_2s += int(seconds > 2.)
                        self.max_warm_roundtrip_sec = max(self.max_warm_roundtrip_sec, seconds)
                    self.renderer_name = reply['renderer']['gl_renderer']
                    receipt = dict(identity(job), received_monotonic_ns=received,
                        roundtrip_sec=seconds, render_sec=reply['render_sec'], encode_sec=reply['encode_sec'],
                        consumer_read_validate_sec=(received-decode_started)/1e9,
                        response_sha256=sha(response_raw),
                        pixels_sha256=reply['pixels_sha256'], worker_id=status['worker_id'],
                        time_source='original_Ubuntu_capture_no_restamp',
                        selected_capture_wall_budget_sec=capture_budget_sec(self.session, frame_index),
                        exceeds_original_warm_2s=bool(frame_index > 0 and seconds > 2.))
                    publish(path/'consumed.json', receipt); self.events.write(dumps(receipt).decode()+'\n')
                    self.count += 1
                    return rgb, depth
                time.sleep(.001)
            raise TimeoutError('Windows RGB-D original request deadline elapsed')
        except BaseException as exc:
            self.failure = type(exc).__name__+': '+str(exc)
            publish(path/'cancelled.json', dict(error=self.failure, monotonic_ns=time.monotonic_ns(),
                capture_elapsed_wall_sec=(time.monotonic_ns()-began)/1e9,
                selected_capture_wall_budget_sec=capture_budget_sec(self.session, frame_index)))
            raise

    def metrics(self):
        return dict(frames=self.count, roundtrip_sec=self.total_roundtrip_sec,
            max_roundtrip_sec=self.max_roundtrip_sec,
            warm_frames_over_original_2s=self.warm_frames_over_original_2s,
            max_warm_roundtrip_sec=self.max_warm_roundtrip_sec,
            transport_policy=self.session.get('transport_policy'), real_time_accepted=False, windows_render_sec=self.remote_render_sec,
            windows_encode_sec=self.remote_encode_sec, ubuntu_opengl_calls=0,
            cpu_fallback=False, failure=self.failure, synchronous_source_order=True,
            durability=self.durability)

    def configure_finalization(self, progress):
        if self.closed or self.finalization is not None:
            raise RuntimeError('one drained durable sealing phase required')
        self.finalization=progress

    def close(self):
        if not self.closed:
            self.closed = True; self.events.close(); atom(self.root/'closed.json', self.metrics())
            began = time.monotonic()
            try:
                self.durability = (durable_flush(self.root,progress=self.finalization.update)
                    if self.finalization is not None else durable_flush(self.root))
            except BaseException as exc:
                if self.finalization is not None:
                    try:self.finalization.fail(exc)
                    except OSError:pass
                raise
            self.durability['wall_sec'] = time.monotonic()-began
