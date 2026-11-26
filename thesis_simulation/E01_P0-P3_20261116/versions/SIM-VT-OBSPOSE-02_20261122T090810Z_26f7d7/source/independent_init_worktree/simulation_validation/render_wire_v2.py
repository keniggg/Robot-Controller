"""Data-only Windows RGB-D contract; source clocks and floating state are lossless."""
import base64
import io
import math
from pathlib import Path, PurePosixPath
import re
import stat
import xml.etree.ElementTree as ET
import zipfile
import zlib

try:
    from .gpu_wire import dumps, loads, sha
except ImportError:
    from gpu_wire import dumps, loads, sha

WIDTH, HEIGHT = 653, 489
MAX_SCENE = 64 * 1024**2
MAX_ARCHIVE = 32 * 1024**2
PIXEL_BYTES = WIDTH * HEIGHT * 7
IDENTITY = ('session_id', 'run_id', 'scene_sha256', 'model_sha256', 'state_sha256',
            'frame_index', 'sequence', 'cycle', 'stamp_ns', 'epoch_ns', 'simulation_time_sec')


def digest(value):
    if not isinstance(value, str) or not re.fullmatch('[0-9a-f]{64}', value):
        raise ValueError('SHA256 identity required')
    return value


def integer(value, low, high):
    if type(value) is not int or not low <= value <= high:
        raise ValueError('bounded integer required')
    return value


def finite(value, low, high):
    if type(value) not in (float, int) or not math.isfinite(value) or not low <= value <= high:
        raise ValueError('bounded finite number required')
    return value


def capture_budget_sec(session, frame_index):
    """Wall-time capture bound; the functional contrast requires explicit scope."""
    integer(frame_index, 0, 10**12)
    warm_budget = 2.0
    if 'transport_policy' in session:
        policy = session['transport_policy']
        if (not isinstance(policy, dict) or set(policy) != {
                'schema', 'name', 'warm_frame_wall_budget_sec'}
                or session.get('purpose') != 'complete_closure_task'
                or session.get('task_clock_mode') != 'physics'):
            raise ValueError('explicit complete-task physics-clock transport policy required')
        integer(policy['schema'], 1, 1)
        if policy['name'] == 'source_time_functional_4s_v1':
            warm_budget = finite(policy['warm_frame_wall_budget_sec'], 4.0, 4.0)
        elif policy['name'] == 'source_time_functional_30s_v1':
            warm_budget = finite(policy['warm_frame_wall_budget_sec'], 30.0, 30.0)
        else:
            raise ValueError('unknown render transport policy')
    return 120.0 if frame_index == 0 else warm_budget


def identity(value):
    result = {k: value[k] for k in IDENTITY}
    for key in ('scene_sha256', 'model_sha256', 'state_sha256'): digest(result[key])
    for key, prefix in (('session_id', 'render-'), ('run_id', 'mujoco-')):
        if not isinstance(result[key], str) or not re.fullmatch(prefix+'[0-9a-f]{32}', result[key]):
            raise ValueError('actual isolated session/run identity required')
    for key in ('frame_index', 'sequence', 'cycle'): integer(result[key], 0, 10**12)
    for key in ('stamp_ns', 'epoch_ns'): integer(result[key], 1, 2**63-1)
    finite(result['simulation_time_sec'], 0, 3600)
    if result['stamp_ns'] != result['epoch_ns'] + round(result['simulation_time_sec'] * 1e9):
        raise ValueError('original source timestamp differs from captured simulation time')
    return result


def state_bytes(state):
    import numpy as np
    value = np.asarray(state, dtype='<f8')
    if value.ndim != 1 or not 1 <= len(value) <= 4096 or not np.all(np.isfinite(value)):
        raise ValueError('bounded finite one-dimensional physical state required')
    return value.tobytes()


def validate_request(job, session):
    import numpy as np
    identity(job)
    if (set(job) != set(IDENTITY) | {'schema', 'kind', 'state_b64', 'state_size', 'state_spec',
            'created_monotonic_ns', 'deadline_monotonic_ns'} or job['schema'] != 1
            or job['kind'] != 'actual_state_rgbd_render' or job['session_id'] != session['session_id']):
        raise ValueError('typed render request only')
    integer(job['frame_index'], 0, session['max_frames']-1)
    integer(job['state_size'], 1, 4096); integer(job['state_spec'], 1, 8191)
    if not job['state_spec'] & 1: raise ValueError('state must include actual simulation time')
    for key in ('created_monotonic_ns', 'deadline_monotonic_ns'): integer(job[key], 1, 2**63-1)
    budget = (job['deadline_monotonic_ns'] - job['created_monotonic_ns']) / 1e9
    if not 0 < budget <= capture_budget_sec(session, job['frame_index']):
        raise ValueError('bounded first-frame / warmed-frame deadline required')
    raw = base64.b64decode(job['state_b64'], validate=True)
    if len(raw) != 8 * job['state_size'] or sha(raw) != job['state_sha256']:
        raise ValueError('physical state digest/size differs')
    state = np.frombuffer(raw, dtype='<f8')
    if not np.all(np.isfinite(state)) or float(state[0]) != job['simulation_time_sec']:
        raise ValueError('state and source time differ')
    return state.copy()


def encode_pixels(rgb, depth):
    import numpy as np
    if rgb.shape != (HEIGHT, WIDTH, 3) or rgb.dtype != np.uint8:
        raise ValueError('original RGB shape/type required')
    if depth.shape != (HEIGHT, WIDTH) or depth.dtype != np.float32 or not np.all(np.isfinite(depth)):
        raise ValueError('original finite float32 metric depth required')
    color = np.ascontiguousarray(rgb)
    distance = np.ascontiguousarray(depth, dtype='<f4')
    raw = color.tobytes() + distance.tobytes()
    bits = distance.view('<u4')
    # Per-row modular differences preserve every bit, including signed zero and
    # subnormals. Rows and frames decode independently, without a previous frame.
    color_delta = np.empty_like(color)
    color_delta[:, 0] = color[:, 0]
    np.subtract(color[:, 1:], color[:, :-1], out=color_delta[:, 1:])
    bits_delta = np.empty_like(bits)
    bits_delta[:, 0] = bits[:, 0]
    np.subtract(bits[:, 1:], bits[:, :-1], out=bits_delta[:, 1:])
    transformed = (np.ascontiguousarray(color_delta.transpose(2, 0, 1)).tobytes()
        + np.ascontiguousarray(bits_delta.view(np.uint8).reshape(
            HEIGHT, WIDTH, 4).transpose(2, 0, 1)).tobytes())
    return dict(encoding='left_delta_planes_zlib1_v1', pixels_sha256=sha(raw),
                pixels_b64=base64.b64encode(zlib.compress(transformed, 1)).decode('ascii'))


def decode_pixels(value):
    import numpy as np
    encoding = value['encoding']
    if encoding not in ('zlib_rgb8_depth_f32le', 'left_delta_planes_zlib1_v1'):
        raise ValueError('lossless pixels required')
    digest(value['pixels_sha256'])
    if not isinstance(value['pixels_b64'], str) or len(value['pixels_b64']) > 4 * PIXEL_BYTES:
        raise ValueError('bounded compressed pixels required')
    packed = base64.b64decode(value['pixels_b64'], validate=True)
    decoder = zlib.decompressobj(); transformed = decoder.decompress(packed, PIXEL_BYTES+1)
    if (len(transformed) != PIXEL_BYTES or not decoder.eof or decoder.unused_data
            or decoder.unconsumed_tail):
        raise ValueError('pixel size or compressed stream differs')
    split = WIDTH * HEIGHT * 3
    if encoding == 'left_delta_planes_zlib1_v1':
        color_delta = np.frombuffer(transformed[:split], np.uint8).reshape(
            3, HEIGHT, WIDTH).transpose(1, 2, 0).copy()
        bits_delta = np.frombuffer(transformed[split:], np.uint8).reshape(
            4, HEIGHT, WIDTH).transpose(1, 2, 0).copy().view('<u4').reshape(HEIGHT, WIDTH)
        rgb = np.cumsum(color_delta, axis=1, dtype=np.uint8)
        bits = np.cumsum(bits_delta, axis=1, dtype=np.uint32)
        raw = rgb.tobytes() + bits.astype('<u4', copy=False).tobytes()
    else:
        raw = transformed
        rgb = np.frombuffer(raw[:split], np.uint8).reshape(HEIGHT, WIDTH, 3).copy()
    if sha(raw) != value['pixels_sha256']:
        raise ValueError('original pixel hash differs')
    depth = np.frombuffer(raw[split:], '<f4').reshape(HEIGHT, WIDTH).copy()
    if not np.all(np.isfinite(depth)): raise ValueError('nonfinite rendered depth')
    return rgb, depth


def validate_renderer(report):
    integer(report.get('physical_steps'), 0, 0); integer(report.get('blocked_step_attempts'), 0, 0)
    if (report.get('mujoco_version') != '3.2.3' or report.get('platform') != 'win32'
            or report.get('physical_steps') != 0 or report.get('blocked_step_attempts') != 0
            or report.get('cpu_fallback') is not False
            or 'NVIDIA' not in report.get('gl_vendor', '').upper()
            or 'RTX 4070' not in report.get('gl_renderer', '').upper()):
        raise ValueError('actual native Windows RTX 4070 renderer and zero stepping required')
    for name in ('gl_vendor', 'gl_renderer', 'gl_version'):
        if not isinstance(report.get(name), str) or not 0 < len(report[name]) < 512:
            raise ValueError('bounded actual OpenGL report required')


def validate_reply(reply, job, worker_id):
    if identity(reply) != identity(job) or reply.get('worker_id') != worker_id:
        raise ValueError('frame/worker/source identity differs; no substitution')
    if set(reply) != set(IDENTITY) | {'worker_id', 'renderer', 'render_sec', 'encode_sec',
            'encoding', 'pixels_sha256', 'pixels_b64'}:
        raise ValueError('only RGB-D render response fields accepted')
    validate_renderer(reply['renderer'])
    finite(reply['render_sec'], 0, 120); finite(reply['encode_sec'], 0, 120)
    return decode_pixels(reply)


def safe_name(name):
    if not isinstance(name, str) or not re.fullmatch('[A-Za-z0-9_./-]{1,160}', name):
        raise ValueError('portable scene path required')
    p = PurePosixPath(name)
    if p.is_absolute() or '..' in p.parts or str(p) != name or any(x.startswith('.') for x in p.parts):
        raise ValueError('confined scene path required')
    if name != 'model.xml' and not (len(p.parts) == 2 and p.parts[0] == 'assets'
                                  and p.suffix.lower() in ('.stl', '.obj', '.png')):
        raise ValueError('only model XML and fixed local mesh/texture data accepted')
    return name


def check_xml(raw, files):
    if len(raw) > 1024**2 or b'<!' in raw: raise ValueError('bounded entity-free XML required')
    root = ET.fromstring(raw)
    if root.tag != 'mujoco': raise ValueError('MJCF data required')
    for node in root.iter():
        if node.tag in ('include', 'plugin', 'extension'): raise ValueError('external/plugin code forbidden')
        for key in ('meshdir', 'texturedir', 'assetdir'):
            if key in node.attrib and node.get(key) not in ('assets', 'assets/'):
                raise ValueError('assets must be local to scene')
        if 'file' in node.attrib:
            if node.tag not in ('mesh', 'texture'): raise ValueError('unreviewed file-bearing MJCF element')
            name = node.get('file')
            if '/' in name or '\\' in name or 'assets/'+name not in files:
                raise ValueError('MJCF asset reference escaped or missing')
    camera = root.find(".//camera[@name='unknown_rgbd']")
    if camera is None or camera.get('resolution') != '653 489':
        raise ValueError('original named 653 x 489 camera required')


def scene_manifest(manifest):
    files = {safe_name(k): digest(v) for k, v in manifest['files'].items() if k != 'frames.json'}
    if 'model.xml' not in files or not 1 <= len(files) <= 128:
        raise ValueError('bounded scene data required')
    if len(set(k.casefold() for k in files)) != len(files):
        raise ValueError('case-insensitive Windows asset collision')
    if files['model.xml'] != manifest['model_sha256']: raise ValueError('model digest differs')
    return dict(model_sha256=digest(manifest['model_sha256']), files=files,
                state_spec=integer(manifest['state_spec'], 1, 8191),
                state_size=integer(manifest['state_size'], 1, 4096))


def scene_key(manifest):
    # Canonical, independent of JSON key insertion order and source run label.
    return sha(dumps({k: (dict(sorted(v.items())) if isinstance(v, dict) else v)
                      for k, v in sorted(scene_manifest(manifest).items())}))


def pack_scene(root, manifest):
    root = Path(root).resolve(strict=True); info = scene_manifest(manifest)
    out = io.BytesIO(); total = 0
    with zipfile.ZipFile(out, 'w', compression=zipfile.ZIP_DEFLATED, compresslevel=1) as archive:
        for name, checksum in sorted(info['files'].items()):
            p = root/name
            if p.resolve(strict=True) != p.absolute(): raise ValueError('scene symlink forbidden')
            total += p.stat().st_size
            if total > MAX_SCENE: raise ValueError('scene too large')
            raw = p.read_bytes()
            if sha(raw) != checksum: raise ValueError('scene source changed')
            if name == 'model.xml': check_xml(raw, info['files'])
            archive.writestr(name, raw)
    raw = out.getvalue()
    if len(raw) > MAX_ARCHIVE: raise ValueError('scene archive too large')
    return raw


def unpack_scene(raw, manifest, output):
    info = scene_manifest(manifest)
    if len(raw) > MAX_ARCHIVE: raise ValueError('scene archive too large')
    content = {}; total = 0
    with zipfile.ZipFile(io.BytesIO(raw)) as archive:
        if sorted(archive.namelist()) != sorted(info['files']): raise ValueError('unexpected/duplicate scene paths')
        for item in archive.infolist():
            safe_name(item.filename)
            if stat.S_ISLNK(item.external_attr >> 16) or item.flag_bits & 1:
                raise ValueError('symlink/encrypted scene forbidden')
            total += item.file_size
            if total > MAX_SCENE: raise ValueError('inflated scene too large')
            data = archive.read(item)
            if sha(data) != info['files'][item.filename]: raise ValueError('scene asset digest differs')
            content[item.filename] = data
    check_xml(content['model.xml'], info['files'])
    output = Path(output)
    if output.exists() or output.parent.resolve(strict=True) != output.parent.absolute():
        raise ValueError('fresh local scene directory required')
    output.mkdir(); (output/'assets').mkdir()
    for name, data in content.items():
        with (output/name).open('xb') as stream: stream.write(data)
    return output
