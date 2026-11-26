"""Transport/scene rejection tests only; reports here are synthetic, not GPU qualification."""
import base64
import io
import zipfile
import zlib
import numpy as np
import pytest
from .gpu_wire import sha
from .render_wire import (WIDTH, HEIGHT, PIXEL_BYTES, identity, state_bytes, validate_request,
    encode_pixels, decode_pixels, validate_reply, validate_renderer, safe_name, check_xml,
    pack_scene, unpack_scene, scene_key)


def report():
    return dict(mujoco_version='3.2.3', platform='win32', physical_steps=0, blocked_step_attempts=0,
                cpu_fallback=False, gl_vendor='NVIDIA Corporation', gl_renderer='NVIDIA GeForce RTX 4070', gl_version='4.6')


def request(now=1000000000000):
    raw = state_bytes([.068, -.0, 1.2345678901234567])
    return dict(schema=1, kind='actual_state_rgbd_render', session_id='render-'+'1'*32, run_id='mujoco-'+'2'*32,
        scene_sha256='3'*64, model_sha256='4'*64, state_sha256=sha(raw), frame_index=0, sequence=2, cycle=0,
        epoch_ns=1794361000000000001, stamp_ns=1794361000068000001, simulation_time_sec=.068,
        state_b64=base64.b64encode(raw).decode(), state_size=3, state_spec=8191,
        created_monotonic_ns=now, deadline_monotonic_ns=now+2_000_000_000)


def pixels():
    rgb = np.arange(HEIGHT*WIDTH*3, dtype=np.uint8).reshape(HEIGHT, WIDTH, 3)
    depth = np.linspace(.01, 2, HEIGHT*WIDTH, dtype=np.float32).reshape(HEIGHT, WIDTH)
    return rgb, depth


def reply(job, worker='synthetic-unit-worker'):
    return dict(identity(job), worker_id=worker, renderer=report(), render_sec=.01, encode_sec=.002,
                **encode_pixels(*pixels()))


def scene(tmp_path):
    root = tmp_path/'source'; root.mkdir(); (root/'assets').mkdir()
    xml = b'<mujoco><compiler meshdir="assets"/><asset><mesh file="part.STL"/></asset><worldbody><camera name="unknown_rgbd" resolution="653 489"/></worldbody></mujoco>'
    (root/'model.xml').write_bytes(xml); (root/'assets/part.STL').write_bytes(b'unit asset data')
    m = dict(files={'model.xml': sha(xml), 'assets/part.STL': sha(b'unit asset data')},
             model_sha256=sha(xml), state_spec=8191, state_size=3)
    return root, m


def test_pixels_and_signed_f64_state_are_lossless():
    rgb, depth = pixels(); a, b = decode_pixels(encode_pixels(rgb, depth))
    assert rgb.tobytes() == a.tobytes() and depth.tobytes() == b.tobytes()
    job = request(); state = validate_request(job, dict(session_id=job['session_id'], max_frames=100))
    assert state.tobytes() == base64.b64decode(job['state_b64']) and np.signbit(state[1])
    assert identity(job)['stamp_ns'] == 1794361000068000001


@pytest.mark.parametrize('field,value', [('stamp_ns', 1794361000068000002), ('state_sha256', '0'*64),
    ('state_size', 4), ('state_spec', 0), ('frame_index', True), ('simulation_time_sec', float('nan')),
    ('created_monotonic_ns', 0), ('deadline_monotonic_ns', 999999999999), ('kind', 'control')])
def test_bad_source_requests_rejected(field, value):
    job = request(); job[field] = value
    with pytest.raises((ValueError, TypeError)): validate_request(job, dict(session_id='render-'+'1'*32, max_frames=100))


@pytest.mark.parametrize('field,value', [('mujoco_version', '3.3.0'), ('platform', 'linux'),
    ('gl_renderer', 'llvmpipe'), ('gl_vendor', 'Mesa'), ('physical_steps', 1),
    ('blocked_step_attempts', 1), ('cpu_fallback', True), ('physical_steps', False)])
def test_software_other_runtime_or_stepping_cannot_qualify(field, value):
    r = report(); r[field] = value
    with pytest.raises(ValueError): validate_renderer(r)


@pytest.mark.parametrize('field', ['session_id', 'run_id', 'scene_sha256', 'model_sha256', 'state_sha256', 'stamp_ns', 'frame_index', 'worker_id'])
def test_frame_identity_substitution_rejected(field):
    job = request(); r = reply(job); r[field] = r[field]+1 if type(r[field]) is int else 'wrong'
    with pytest.raises(ValueError): validate_reply(r, job, 'synthetic-unit-worker')


@pytest.mark.parametrize('packed', [b'bad', zlib.compress(b'a'*(PIXEL_BYTES+1)), zlib.compress(b'a'*PIXEL_BYTES)+b'tail'])
def test_truncated_oversized_or_trailed_pixels_rejected(packed):
    r = dict(encoding='zlib_rgb8_depth_f32le', pixels_sha256=sha(b'a'*PIXEL_BYTES), pixels_b64=base64.b64encode(packed).decode())
    with pytest.raises((ValueError, zlib.error)): decode_pixels(r)


@pytest.mark.parametrize('name', ['../a', '/model.xml', 'assets/../../x.STL', 'assets\\x.STL',
    'assets/a.py', 'assets/a.dll', 'C:/assets/x.STL', './model.xml', 'assets/.a.STL'])
def test_scene_path_and_executable_rejected(name):
    with pytest.raises(ValueError): safe_name(name)


@pytest.mark.parametrize('insertion', ['<include file="other.xml"/>', '<extension><plugin plugin="x"/></extension>',
    '<compiler meshdir="../../"/>', '<asset><mesh file="../outside.STL"/></asset>', '<!DOCTYPE x>'])
def test_external_xml_rejected(insertion):
    raw = ('<mujoco>'+insertion+'<worldbody><camera name="unknown_rgbd" resolution="653 489"/></worldbody></mujoco>').encode()
    with pytest.raises(ValueError): check_xml(raw, {})


def test_verified_scene_roundtrip_and_no_overwrite(tmp_path):
    root, m = scene(tmp_path); raw = pack_scene(root, m)
    out = unpack_scene(raw, m, tmp_path/'destination')
    assert all((root/n).read_bytes() == (out/n).read_bytes() for n in m['files'])
    assert scene_key(m) == scene_key(dict(m, files=dict(reversed(list(m['files'].items())))))
    with pytest.raises(ValueError): unpack_scene(raw, m, out)
    changed = dict(m, files=dict(m['files'], **{'assets/part.STL': '0'*64}))
    with pytest.raises(ValueError): unpack_scene(raw, changed, tmp_path/'changed')


def test_zip_duplicate_and_symlink_rejected(tmp_path):
    _, m = scene(tmp_path)
    for kind in ('duplicate', 'symlink'):
        out = io.BytesIO()
        with zipfile.ZipFile(out, 'w') as z:
            for name in m['files']:
                item = zipfile.ZipInfo(name)
                if kind == 'symlink': item.external_attr = 0o120777 << 16
                z.writestr(item, b'bad')
            if kind == 'duplicate': z.writestr('model.xml', b'bad')
        with pytest.raises(ValueError): unpack_scene(out.getvalue(), m, tmp_path/kind)
