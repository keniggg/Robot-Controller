"""Candidate lossless-codec rejection/portability checks; no GPU or physics claims."""
import base64
import zlib

import numpy as np
import pytest

from . import render_wire, render_wire_v2 as wire
from .gpu_wire import sha
from .test_render_wire import pixels, reply, request


@pytest.mark.parametrize('layout', ['c', 'fortran', 'strided'])
def test_all_finite_float_bits_and_rgb_extremes_roundtrip(layout):
    rng = np.random.default_rng(20261111)
    bits = rng.integers(0, 2**32, (wire.HEIGHT, wire.WIDTH), dtype=np.uint32)
    bits[(bits & 0x7f800000) == 0x7f800000] ^= np.uint32(0x00800000)
    bits[0, :8] = [0, 0x80000000, 1, 0x80000001, 0x7f7fffff, 0xff7fffff, 0x00800000, 0x80800000]
    depth = bits.view(np.float32)
    rgb = rng.integers(0, 256, (wire.HEIGHT, wire.WIDTH, 3), dtype=np.uint8)
    if layout == 'fortran': rgb, depth = np.asfortranarray(rgb), np.asfortranarray(depth)
    if layout == 'strided': rgb, depth = rgb[:, ::-1], depth[:, ::-1]
    actual = wire.decode_pixels(wire.encode_pixels(rgb, depth))
    assert rgb.tobytes() == actual[0].tobytes()
    assert depth.tobytes() == actual[1].tobytes()


@pytest.mark.parametrize('codec', [render_wire, wire])
def test_legacy_and_new_decode_preserve_original_depth_bits(codec):
    rgb, depth = pixels()
    actual = wire.decode_pixels(codec.encode_pixels(rgb, depth))
    assert rgb.tobytes() == actual[0].tobytes() and depth.tobytes() == actual[1].tobytes()


@pytest.mark.parametrize('fault', ['truncated', 'trailing', 'overlong', 'hash', 'encoding', 'invalid_base64'])
def test_bad_pixel_stream_rejected(fault):
    value = wire.encode_pixels(*pixels()); packed = base64.b64decode(value['pixels_b64'])
    if fault == 'truncated': packed = packed[:-2]
    elif fault == 'trailing': packed += b'extra'
    elif fault == 'overlong': packed = zlib.compress(b'\0'*(wire.PIXEL_BYTES+1))
    elif fault == 'hash': value['pixels_sha256'] = '0'*64
    elif fault == 'encoding': value['encoding'] = 'lossy_depth16'
    elif fault == 'invalid_base64': value['pixels_b64'] = '!'
    if fault != 'invalid_base64': value['pixels_b64'] = base64.b64encode(packed).decode()
    with pytest.raises((ValueError, zlib.error)): wire.decode_pixels(value)


@pytest.mark.parametrize('value', [np.nan, np.inf, -np.inf])
def test_nonfinite_input_depth_rejected(value):
    rgb, depth = pixels(); depth[2, 3] = value
    with pytest.raises(ValueError): wire.encode_pixels(rgb, depth)


def test_reconstructed_nonfinite_depth_rejected_even_with_matching_hash():
    # Independently construct the wire transform; the encoder rejects NaN first.
    rgb = np.zeros((wire.HEIGHT, wire.WIDTH, 3), np.uint8)
    bits = np.zeros((wire.HEIGHT, wire.WIDTH), dtype='<u4'); bits[0, 0] = 0x7fc01234
    delta = np.empty_like(bits); delta[:, 0] = bits[:, 0]
    np.subtract(bits[:, 1:], bits[:, :-1], out=delta[:, 1:])
    raw = rgb.tobytes() + bits.tobytes()
    planes = rgb.transpose(2, 0, 1).tobytes() + delta.view(np.uint8).reshape(
        wire.HEIGHT, wire.WIDTH, 4).transpose(2, 0, 1).tobytes()
    value = dict(encoding='left_delta_planes_zlib1_v1', pixels_sha256=sha(raw),
                 pixels_b64=base64.b64encode(zlib.compress(planes, 1)).decode())
    with pytest.raises(ValueError, match='nonfinite'): wire.decode_pixels(value)


@pytest.mark.parametrize('field', ['stamp_ns', 'state_sha256', 'worker_id'])
def test_new_codec_does_not_relax_frame_identity(field):
    job = request(); value = dict(reply(job), **wire.encode_pixels(*pixels()))
    value[field] = value[field]+1 if isinstance(value[field], int) else 'wrong'
    with pytest.raises(ValueError): wire.validate_reply(value, job, 'synthetic-unit-worker')


def test_codec_does_not_change_other_contracts():
    import ast
    from pathlib import Path
    def untouched(module):
        source=Path(module.__file__).read_text()
        if module is wire:
            replacement="capture_budget_sec(session, job['frame_index'])"
            assert source.count(replacement)==1
            source=source.replace(replacement,"(120 if job['frame_index'] == 0 else 2)")
        tree = ast.parse(source)
        tree.body = [n for n in tree.body if not isinstance(n, ast.FunctionDef)
                     or n.name not in ('encode_pixels', 'decode_pixels', 'capture_budget_sec')]
        return ast.dump(tree)
    assert untouched(render_wire) == untouched(wire)
