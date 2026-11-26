"""Single-frame local probe of raw RGB8 plus little-endian float32 depth."""
import base64
import ctypes as ct
import hashlib
import re
import time

import numpy as np

WIDTH, HEIGHT = 653, 489
COLOR_BYTES = WIDTH * HEIGHT * 3
FRAME_BYTES = WIDTH * HEIGHT * 7
ENCODING = 'raw_rgb8_depth_f32le_zstd1_local_diagnostic_v1'
MAGIC = b'\x28\xb5\x2f\xfd'
SIZE = ct.c_size_t
POINTER = ct.c_void_p
READONLY_BYTES = ct.c_char_p


class LocalZstdRGBD:
    """One sequential offline owner with bounded native contexts and buffers."""

    def __init__(self, library_path):
        self.api = ct.CDLL(str(library_path))
        functions = {
            'ZSTD_versionNumber': (ct.c_uint, ()),
            'ZSTD_compressBound': (SIZE, (SIZE,)),
            'ZSTD_createCCtx': (POINTER, ()),
            'ZSTD_freeCCtx': (SIZE, (POINTER,)),
            'ZSTD_createDCtx': (POINTER, ()),
            'ZSTD_freeDCtx': (SIZE, (POINTER,)),
            'ZSTD_compressCCtx': (SIZE, (POINTER, POINTER, SIZE, POINTER, SIZE, ct.c_int)),
            'ZSTD_decompressDCtx': (SIZE, (POINTER, POINTER, SIZE, READONLY_BYTES, SIZE)),
            'ZSTD_getFrameContentSize': (ct.c_ulonglong, (READONLY_BYTES, SIZE)),
            'ZSTD_findFrameCompressedSize': (SIZE, (READONLY_BYTES, SIZE)),
            'ZSTD_getDictID_fromFrame': (ct.c_uint, (READONLY_BYTES, SIZE)),
            'ZSTD_isError': (ct.c_uint, (SIZE,)),
        }
        for name, (restype, argtypes) in functions.items():
            function = getattr(self.api, name)
            function.restype = restype
            function.argtypes = argtypes
        self.version = self.api.ZSTD_versionNumber()
        if self.version != 10404:
            raise ValueError('exact installed Zstd 1.4.4 required')
        self.capacity = self.api.ZSTD_compressBound(FRAME_BYTES)
        if not FRAME_BYTES <= self.capacity <= FRAME_BYTES + 16 * 1024:
            raise ValueError('invalid native compress bound')
        self.raw = bytearray(FRAME_BYTES)
        self.raw_wire = (ct.c_ubyte * FRAME_BYTES).from_buffer(self.raw)
        self.packed = (ct.c_ubyte * self.capacity)()
        self.decoded = bytearray(FRAME_BYTES)
        self.decoded_wire = (ct.c_ubyte * FRAME_BYTES).from_buffer(self.decoded)
        self.last_encode_phases_ns = None
        self.last_decode_phases_ns = None
        self.cctx = None
        self.dctx = None

    def __enter__(self):
        self.cctx = self.api.ZSTD_createCCtx()
        self.dctx = self.api.ZSTD_createDCtx()
        if not self.cctx or not self.dctx:
            self.__exit__(None, None, None)
            raise MemoryError('native codec contexts unavailable')
        return self

    def __exit__(self, *ignored):
        if self.cctx:
            self.api.ZSTD_freeCCtx(self.cctx)
            self.cctx = None
        if self.dctx:
            self.api.ZSTD_freeDCtx(self.dctx)
            self.dctx = None

    def _compress_owner_buffer(self, count):
        if not self.cctx or type(count) is not int or not 0 < count <= FRAME_BYTES:
            raise ValueError('invalid local encode buffer size')
        result = self.api.ZSTD_compressCCtx(
            self.cctx, self.packed, self.capacity, self.raw_wire, count, 1)
        if self.api.ZSTD_isError(result) or not 0 < result <= self.capacity:
            raise ValueError('native frame compression failed')
        return memoryview(self.packed).cast('B')[:result]

    def encode_pixels(self, rgb, depth):
        started = time.perf_counter_ns()
        if rgb.shape != (HEIGHT, WIDTH, 3) or rgb.dtype != np.uint8:
            raise ValueError('original RGB shape/type required')
        if depth.shape != (HEIGHT, WIDTH) or depth.dtype != np.float32 or not np.all(np.isfinite(depth)):
            raise ValueError('original finite float32 metric depth required')
        target = memoryview(self.raw)
        target[:COLOR_BYTES] = memoryview(np.ascontiguousarray(rgb)).cast('B')
        target[COLOR_BYTES:] = memoryview(np.ascontiguousarray(depth, dtype='<f4')).cast('B')
        copied = time.perf_counter_ns()
        digest = hashlib.sha256(self.raw).hexdigest()
        hashed = time.perf_counter_ns()
        compressed = self._compress_owner_buffer(FRAME_BYTES)
        packed = time.perf_counter_ns()
        encoded = base64.b64encode(compressed).decode('ascii')
        completed = time.perf_counter_ns()
        self.last_encode_phases_ns = dict(validate_copy=copied - started,
            pixel_sha=hashed - copied, native_compress=packed - hashed,
            base64=completed - packed)
        return dict(encoding=ENCODING, pixels_sha256=digest, pixels_b64=encoded)

    def decode_pixels(self, value):
        started = time.perf_counter_ns()
        if value.get('encoding') != ENCODING:
            raise ValueError('local Zstd diagnostic encoding required')
        digest = value.get('pixels_sha256')
        if not isinstance(digest, str) or not re.fullmatch('[0-9a-f]{64}', digest):
            raise ValueError('SHA256 identity required')
        encoded = value.get('pixels_b64')
        if not isinstance(encoded, str) or not 0 < len(encoded) <= 4 * ((self.capacity + 2) // 3):
            raise ValueError('bounded compressed pixels required')
        packed = base64.b64decode(encoded, validate=True)
        unwrapped = time.perf_counter_ns()
        n = len(packed)
        if (not self.dctx or not 0 < n <= self.capacity or packed[:4] != MAGIC
                or self.api.ZSTD_getFrameContentSize(packed, n) != FRAME_BYTES
                or self.api.ZSTD_getDictID_fromFrame(packed, n) != 0):
            raise ValueError('exact-sized dictionary-free Zstd frame required')
        first_frame_size = self.api.ZSTD_findFrameCompressedSize(packed, n)
        if self.api.ZSTD_isError(first_frame_size) or first_frame_size != n:
            raise ValueError('one complete frame with no residual bytes required')
        valid_frame = time.perf_counter_ns()
        expanded = self.api.ZSTD_decompressDCtx(
            self.dctx, self.decoded_wire, FRAME_BYTES, packed, n)
        if self.api.ZSTD_isError(expanded) or expanded != FRAME_BYTES:
            raise ValueError('exact-size native decompression failed')
        decompressed = time.perf_counter_ns()
        if hashlib.sha256(self.decoded).hexdigest() != digest:
            raise ValueError('original pixel hash differs')
        hashed = time.perf_counter_ns()
        rgb = np.frombuffer(self.decoded, np.uint8, count=COLOR_BYTES).reshape(
            HEIGHT, WIDTH, 3).copy()
        depth = np.frombuffer(self.decoded, '<f4', offset=COLOR_BYTES).reshape(HEIGHT, WIDTH).copy()
        if not np.all(np.isfinite(depth)):
            raise ValueError('nonfinite rendered depth')
        completed = time.perf_counter_ns()
        self.last_decode_phases_ns = dict(base64_and_identity=unwrapped - started,
            frame_checks=valid_frame - unwrapped, native_decompress=decompressed - valid_frame,
            pixel_sha=hashed - decompressed, copy_and_finite=completed - hashed)
        return rgb, depth
