"""Bit-level checks for Ubuntu-only final-buffer reconstruction."""
import base64
import zlib

import numpy as np
import pytest

from . import render_wire, render_wire_v2, render_decode_fast as fast
from .gpu_wire import sha
from .test_render_wire import pixels


@pytest.mark.parametrize('layout',['c','fortran','strided'])
def test_random_finite_bits_extremes_and_owned_outputs(layout):
    rng=np.random.default_rng(20261111)
    bits=rng.integers(0,2**32,(fast.HEIGHT,fast.WIDTH),dtype=np.uint32)
    bits[(bits&0x7f800000)==0x7f800000]^=np.uint32(0x00800000)
    bits[0,:8]=[0,0x80000000,1,0x80000001,0x7f7fffff,0xff7fffff,0x00800000,0x80800000]
    depth=bits.view(np.float32);rgb=rng.integers(0,256,(fast.HEIGHT,fast.WIDTH,3),dtype=np.uint8)
    if layout=='fortran':rgb,depth=np.asfortranarray(rgb),np.asfortranarray(depth)
    if layout=='strided':rgb,depth=rgb[:,::-1],depth[:,::-1]
    value=render_wire_v2.encode_pixels(rgb,depth);a,b=fast.decode_pixels(value)
    assert a.tobytes()==rgb.tobytes() and b.tobytes()==depth.tobytes()
    assert a.flags.c_contiguous and b.flags.c_contiguous and a.flags.writeable and b.flags.writeable
    a[0,0,0]^=255;assert b.tobytes()==depth.tobytes()
    second=fast.decode_pixels(value);assert second[0].tobytes()==rgb.tobytes()
    assert not np.shares_memory(a,second[0]) and not np.shares_memory(a,b)


def test_legacy_pixels_remain_exact():
    rgb,depth=pixels();a,b=fast.decode_pixels(render_wire.encode_pixels(rgb,depth))
    assert a.tobytes()==rgb.tobytes() and b.tobytes()==depth.tobytes()


@pytest.mark.parametrize('fault',['truncated','trailing','oversized','hash','encoding','base64'])
def test_invalid_pixels_rejected(fault):
    value=render_wire_v2.encode_pixels(*pixels());packed=base64.b64decode(value['pixels_b64'])
    if fault=='truncated':packed=packed[:-2]
    if fault=='trailing':packed+=b'trailing'
    if fault=='oversized':packed=zlib.compress(b'\0'*(fast.PIXEL_BYTES+1))
    if fault=='hash':value['pixels_sha256']='0'*64
    if fault=='encoding':value['encoding']='lossy'
    value['pixels_b64']='!' if fault=='base64' else base64.b64encode(packed).decode()
    with pytest.raises((ValueError,zlib.error)):fast.decode_pixels(value)


def test_reconstructed_nan_rejected_with_valid_checksum(monkeypatch):
    from . import test_render_wire_v2 as fixtures
    monkeypatch.setattr(fixtures,'wire',fast)
    fixtures.test_reconstructed_nonfinite_depth_rejected_even_with_matching_hash()
