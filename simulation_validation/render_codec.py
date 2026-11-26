"""Offline candidates for bit-exact RGB-D transport; no renderer or device access."""
import base64
import hashlib
import zlib

import numpy as np

WIDTH, HEIGHT = 653, 489
PIXELS = WIDTH * HEIGHT
PIXEL_BYTES = PIXELS * 7
ENCODINGS = ('planes_zlib1_v1', 'left_delta_planes_zlib1_v1')


def encode_pixels(rgb, depth, encoding):
    if encoding not in ENCODINGS:
        raise ValueError('unsupported codec')
    if rgb.shape != (HEIGHT, WIDTH, 3) or rgb.dtype != np.uint8:
        raise ValueError('original RGB shape/type required')
    if depth.shape != (HEIGHT, WIDTH) or depth.dtype != np.float32 or not np.all(np.isfinite(depth)):
        raise ValueError('original finite float32 metric depth required')
    color = np.ascontiguousarray(rgb)
    distance = np.ascontiguousarray(depth, dtype='<f4')
    raw = color.tobytes() + distance.tobytes()
    bits = distance.view('<u4')
    if encoding == 'left_delta_planes_zlib1_v1':
        color_delta = np.empty_like(color)
        color_delta[:, 0] = color[:, 0]
        np.subtract(color[:, 1:], color[:, :-1], out=color_delta[:, 1:])
        bits_delta = np.empty_like(bits)
        bits_delta[:, 0] = bits[:, 0]
        np.subtract(bits[:, 1:], bits[:, :-1], out=bits_delta[:, 1:])
        color, bits = color_delta, bits_delta
    # Separate equal-significance bytes; no quantization or temporal dependency.
    transformed = color.transpose(2, 0, 1).tobytes() + bits.view(np.uint8).reshape(
        HEIGHT, WIDTH, 4).transpose(2, 0, 1).tobytes()
    return dict(encoding=encoding, pixels_sha256=hashlib.sha256(raw).hexdigest(),
                pixels_b64=base64.b64encode(zlib.compress(transformed, 1)).decode('ascii'))


def decode_pixels(value):
    encoding = value['encoding']
    if encoding not in ENCODINGS:
        raise ValueError('unsupported codec')
    checksum = value['pixels_sha256']
    if (not isinstance(checksum, str) or len(checksum) != 64
            or any(c not in '0123456789abcdef' for c in checksum)):
        raise ValueError('SHA256 identity required')
    text = value['pixels_b64']
    if not isinstance(text, str) or len(text) > 4 * PIXEL_BYTES:
        raise ValueError('bounded compressed pixels required')
    packed = base64.b64decode(text, validate=True)
    decoder = zlib.decompressobj()
    transformed = decoder.decompress(packed, PIXEL_BYTES + 1)
    if (len(transformed) != PIXEL_BYTES or not decoder.eof or decoder.unused_data
            or decoder.unconsumed_tail):
        raise ValueError('pixel size or compressed stream differs')
    color = np.frombuffer(transformed[:3 * PIXELS], np.uint8).reshape(
        3, HEIGHT, WIDTH).transpose(1, 2, 0).copy()
    bits = np.frombuffer(transformed[3 * PIXELS:], np.uint8).reshape(
        4, HEIGHT, WIDTH).transpose(1, 2, 0).copy().view('<u4').reshape(HEIGHT, WIDTH)
    if encoding == 'left_delta_planes_zlib1_v1':
        color = np.cumsum(color, axis=1, dtype=np.uint8)
        bits = np.cumsum(bits, axis=1, dtype=np.uint32)
    raw = color.tobytes() + bits.astype('<u4', copy=False).tobytes()
    if hashlib.sha256(raw).hexdigest() != checksum:
        raise ValueError('original pixel hash differs')
    depth = np.frombuffer(raw[3 * PIXELS:], '<f4').reshape(HEIGHT, WIDTH).copy()
    if not np.all(np.isfinite(depth)):
        raise ValueError('nonfinite rendered depth')
    return color, depth
