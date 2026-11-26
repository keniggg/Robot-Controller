"""Locally reviewed native Windows RGB-D renderer; no physics, shell or package installation."""
import argparse
import http.client
import math
import os
from pathlib import Path
import socket
import ssl
import sys
import time

try:
    from .gpu_wire import MAX_BYTES, atom, dumps, loads, sha
    from .render_wire import (MAX_ARCHIVE, WIDTH, HEIGHT, identity, scene_key, unpack_scene,
                              validate_request, validate_renderer, encode_pixels)
    from .render_state import restore_render_state
except ImportError:
    from gpu_wire import MAX_BYTES, atom, dumps, loads, sha
    from render_wire import (MAX_ARCHIVE, WIDTH, HEIGHT, identity, scene_key, unpack_scene,
                             validate_request, validate_renderer, encode_pixels)
    from render_state import restore_render_state

FILES = ('windows_render_worker.py', 'render_wire.py', 'render_state.py', 'gpu_wire.py')


def checked_package(root):
    root = Path(root).resolve(strict=True); manifest = loads((root/'reviewed_files.json').read_bytes())
    actual = {name: sha((root/name).read_bytes()) for name in FILES}
    if manifest != actual: raise ValueError('locally reviewed renderer sources changed')
    return actual


def pixel_center_depth_renderer(mj, model):
    """Create a single-sample depth buffer without retaining any model edit.

    Some OpenGL backends resolve multi-sample depth at a subpixel location,
    even when segmentation rendering disables multisampling. The source
    camera intrinsics describe pixel centers. RGB keeps its original buffer.
    """
    original = int(model.vis.quality.offsamples)
    try:
        model.vis.quality.offsamples = 0
        renderer = mj.Renderer(model, HEIGHT, WIDTH)
    finally:
        model.vis.quality.offsamples = original
    samples = int(renderer._mjr_context.offSamples)
    if samples != 0:
        renderer.close()
        raise RuntimeError('pixel-center depth requires a single-sample framebuffer')
    return renderer, dict(policy='single_sample_pixel_center_v1',
        framebuffer_samples=samples, source_offsamples=original,
        source_visual_value_restored=True, camera_intrinsics_changed=False,
        physical_model_changed=False, rgb_sampling_changed=False)


class Client:
    def __init__(self, access):
        self.access = access; self.worker_id = None; self.conn = None
        self.context = ssl.create_default_context(cadata=access['certificate_pem'])
        self.context.minimum_version = ssl.TLSVersion.TLSv1_2

    def request(self, route, value=None, binary=False):
        if route not in ('/session', '/register', '/next', '/scene', '/result', '/failure'):
            raise ValueError('render data routes only')
        if self.conn is None or self.conn.sock is None:
            self.close()
            self.conn = http.client.HTTPSConnection('192.168.26.129', 8770, context=self.context, timeout=5.)
            self.conn.connect()
            if sha(self.conn.sock.getpeercert(binary_form=True)) != self.access['certificate_sha256']:
                self.close(); raise ssl.SSLError('pinned simulation certificate differs')
            self.conn.sock.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
        headers = {'Authorization': 'Bearer '+self.access['bearer_token'], 'Content-Type': 'application/json'}
        if self.worker_id: headers['X-Worker-Id'] = self.worker_id
        try:
            self.conn.request('GET' if value is None else 'POST', route,
                body=None if value is None else dumps(value), headers=headers)
            response = self.conn.getresponse(); limit = MAX_ARCHIVE if binary else MAX_BYTES
            raw = response.read(limit+1)
            if len(raw) > limit: raise ValueError('bounded render response exceeded')
            if response.status != 200: raise RuntimeError('render data HTTP %s: %s' % (response.status, raw[:300]))
            return raw if binary else loads(raw)
        except BaseException:
            self.close(); raise  # No active-frame retry or implicit resubmission.

    def close(self):
        if self.conn: self.conn.close()
        self.conn = None


class RenderOnly:
    def __init__(self):
        if sys.platform != 'win32': raise RuntimeError('native Windows renderer required')
        # Use the existing native viewer environment, never WSL EGL or software Mesa.
        os.environ['MUJOCO_GL'] = 'glfw'
        if os.environ.get('LIBGL_ALWAYS_SOFTWARE') == '1': raise RuntimeError('software rendering forbidden')
        import mujoco as mj
        import numpy as np
        if mj.__version__ != '3.2.3': raise RuntimeError('existing MuJoCo 3.2.3 required; no installation')
        self.mj = mj; self.np = np; self.attempts = 0; self.renderer = None; self.scene = None
        self.depth_renderer = None
        def forbidden(*_, **__):
            self.attempts += 1; raise RuntimeError('Windows render worker may not step physics')
        for name in ('mj_step', 'mj_step1', 'mj_step2'): setattr(mj, name, forbidden)
        probe = mj.MjModel.from_xml_string(
            '<mujoco><visual><global offwidth="653" offheight="489"/></visual>'
            '<worldbody><geom size=".01"/></worldbody></mujoco>')
        renderer = mj.Renderer(probe, HEIGHT, WIDTH)
        try:
            from OpenGL import GL
            self.report = dict(mujoco_version=mj.__version__, platform=sys.platform,
                gl_vendor=GL.glGetString(GL.GL_VENDOR).decode(),
                gl_renderer=GL.glGetString(GL.GL_RENDERER).decode(),
                gl_version=GL.glGetString(GL.GL_VERSION).decode(),
                python_executable=sys.executable, python_version=sys.version,
                numpy_version=np.__version__, mujoco_module_sha256=sha(Path(mj.__file__).read_bytes()),
                physical_steps=0, blocked_step_attempts=0, cpu_fallback=False)
            validate_renderer(self.report)
        finally: renderer.close()

    def load(self, root, binding, raw):
        if self.scene is not None: raise ValueError('one immutable scene per finite activation')
        if scene_key(binding['manifest']) != binding['scene_sha256'] or sha(raw) != binding['archive_sha256']:
            raise ValueError('scene descriptor/archive differs')
        scene = unpack_scene(raw, binding['manifest'], Path(root)/'scene')
        self.model = self.mj.MjModel.from_xml_path(str(scene/'model.xml'))
        self.spec = binding['manifest']['state_spec']; self.size = binding['manifest']['state_size']
        if self.mj.mj_stateSize(self.model, self.spec) != self.size:
            raise ValueError('native model compiled state layout differs')
        self.data = self.mj.MjData(self.model)
        self.renderer = self.mj.Renderer(self.model, HEIGHT, WIDTH)
        self.depth_renderer, self.depth_sampling = pixel_center_depth_renderer(self.mj, self.model)
        self.scene = binding

    def render(self, job, session, worker_id):
        state = validate_request(job, session)
        if (job['scene_sha256'] != self.scene['scene_sha256'] or job['run_id'] != self.scene['run_id']
                or job['model_sha256'] != self.scene['manifest']['model_sha256']
                or job['state_size'] != self.size or job['state_spec'] != self.spec):
            raise ValueError('frame belongs to a different compiled scene')
        tick = time.perf_counter()
        restoration = restore_render_state(self.mj, self.model, self.data, state, self.spec)
        self.renderer.update_scene(self.data, camera='unknown_rgbd')
        rgb = self.renderer.render().copy()
        self.depth_renderer.update_scene(self.data, camera='unknown_rgbd')
        self.depth_renderer.enable_depth_rendering()
        try: depth = self.depth_renderer.render().copy()
        finally: self.depth_renderer.disable_depth_rendering()
        after = self.np.empty_like(state); self.mj.mj_getState(self.model, self.data, after, self.spec)
        if state.tobytes() != after.tobytes() or self.attempts:
            raise RuntimeError('render replica state changed or physics stepping was attempted')
        render_sec = time.perf_counter()-tick; tick = time.perf_counter()
        pixels = encode_pixels(rgb, depth)
        return dict(identity(job), worker_id=worker_id,
                    renderer=dict(self.report, snapshot_restore=restoration, depth_sampling=self.depth_sampling),
                    render_sec=render_sec, encode_sec=time.perf_counter()-tick, **pixels)

    def close(self):
        if self.depth_renderer: self.depth_renderer.close()
        if self.renderer: self.renderer.close()


def failure_snapshot(stage, job, reply, polled, broker_remaining, frame_deadline, began, deadline, now):
    """Failure-only local evidence; never copy state, pixels, credentials or arbitrary text."""
    context = dict(stage=stage, frame_identity=None,
        activation_elapsed_sec=now-began, activation_remaining_sec=deadline-now,
        frame_poll_elapsed_sec=None, frame_remaining_sec=None)
    if job is not None:
        try: context['frame_identity'] = identity(job)
        except (KeyError, TypeError, ValueError): pass
    if polled is not None:
        context['frame_poll_elapsed_sec'] = now-polled
        if frame_deadline is not None:
            context['frame_remaining_sec'] = frame_deadline-now
        elif type(broker_remaining) in (int, float) and math.isfinite(broker_remaining):
            context['frame_remaining_sec'] = broker_remaining-(now-polled)
    if reply is not None:
        for key in ('render_sec', 'encode_sec'):
            value = reply.get(key)
            if type(value) in (int, float) and math.isfinite(value) and value >= 0:
                context[key] = value
    return context


def activation(client, session, output, files, stop_file):
    output.mkdir(); renderer = None; count = 0; failure = None; previous = None
    stage = 'poll'; job = reply = polled = broker_remaining = frame_deadline = None
    failure_context = None
    began = time.monotonic(); deadline = began+min(1800., session['lifetime_sec'])
    try:
        if session['worker_files'] != files: raise ValueError('new executable code requires local review')
        renderer = RenderOnly()
        result = client.request('/register', dict(session_id=session['session_id'], files=files, renderer=renderer.report))
        client.worker_id = result['worker_id']; atom(output/'registration.json', dict(result, renderer=renderer.report))
        with (output/'frames.jsonl').open('x', buffering=1) as log:
            while time.monotonic() < deadline and count < session['max_frames']:
                if stop_file and stop_file.exists(): break
                stage = 'poll'; job = reply = broker_remaining = frame_deadline = None
                polled = time.monotonic(); value = client.request('/next')
                if value is None: time.sleep(.005); continue
                if value.get('finished'): break
                job = value['job']; validate_request(job, session)
                if job['frame_index'] != count: raise ValueError('duplicate/out-of-order frame')
                if previous and (job['sequence'] < previous['sequence'] or job['stamp_ns'] <= previous['stamp_ns']):
                    raise ValueError('non-increasing original source frame')
                broker_remaining = value['remaining_sec']
                remaining = broker_remaining-(time.monotonic()-polled)
                if remaining <= 0: raise TimeoutError('capture expired in transfer')
                frame_deadline = time.monotonic()+remaining
                if renderer.scene is None:
                    stage = 'scene_load'
                    renderer.load(output, value['binding'], client.request('/scene', binary=True))
                stage = 'render_encode'
                reply = renderer.render(job, session, client.worker_id)
                stage = 'before_result'
                if time.monotonic() >= min(deadline, frame_deadline):
                    raise TimeoutError('capture expired during Windows rendering')
                stage = 'result_submit'
                receipt = client.request('/result', reply)
                if not receipt['accepted']: raise RuntimeError('Ubuntu rejected expired render; no retry')
                log.write(dumps({k: v for k, v in reply.items() if k != 'pixels_b64'}).decode()+'\n')
                previous = job; count += 1
    except BaseException as exc:
        failure = type(exc).__name__+': '+str(exc)
        try:
            failure_context = failure_snapshot(stage, job, reply, polled, broker_remaining,
                frame_deadline, began, deadline, time.monotonic())
        except BaseException as diagnostic_error:
            failure_context = dict(stage=stage, diagnostic_error_type=type(diagnostic_error).__name__)
        # Failure details are local evidence; no fabricated frame/heartbeat is submitted.
        raise
    finally:
        try:
            if renderer: renderer.close()
        except BaseException:
            if failure is None: raise
        try:
            result = dict(session_id=session['session_id'], frames=count, failure=failure,
                physical_steps=0, blocked_step_attempts=renderer.attempts if renderer else 0,
                complete_task_trials=0, wall_sec=time.monotonic()-began)
            if failure is not None: result['failure_context'] = failure_context
            atom(output/'results.json', result)
        except BaseException:
            if failure is None: raise
        finally:
            client.worker_id = None
            try: client.close()
            except BaseException:
                if failure is None: raise


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--run', action='store_true'); p.add_argument('--watch', action='store_true')
    p.add_argument('--access', type=Path, required=True, help='existing private simulation CUDA client access JSON')
    p.add_argument('--output', type=Path, required=True); p.add_argument('--stop-file', type=Path)
    args = p.parse_args(); files = checked_package(Path(__file__).resolve().parent)
    if not args.run:
        print('PLAN: native Windows RTX 4070 RGB-D only, dedicated 8770 TLS; zero physics; existing viewer/CUDA unchanged.')
        return
    if sys.platform != 'win32': raise RuntimeError('review and run locally in the existing native Windows viewer environment')
    args.output.mkdir(parents=False, exist_ok=True)
    client = Client(loads(args.access.read_bytes()))
    while not (args.stop_file and args.stop_file.exists()):
        try: session = client.request('/session')
        except (OSError, http.client.HTTPException, RuntimeError):
            if not args.watch: raise
            client.close(); time.sleep(2.); continue
        sid = session.get('session_id', '')
        import re
        if not re.fullmatch('render-[0-9a-f]{32}', sid): raise ValueError('invalid activation identity')
        output = args.output/sid
        if output.exists():
            if not args.watch: raise ValueError('activation already attempted; no retry')
            time.sleep(2.); continue
        try: activation(client, session, output, files, args.stop_file)
        except Exception as exc:
            print(type(exc).__name__+': '+str(exc), file=sys.stderr, flush=True)
            if not args.watch: raise
        if not args.watch: break
    client.close()


if __name__ == '__main__': main()
