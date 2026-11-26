"""Candidate diagnostic-only codec; no algorithm, clock or execution authority.

Keep the result subtree in the existing JSON representation. Only ticket arrays
use content-addressed NPY blobs. The decoder also reads unchanged legacy rows.
Timing fields are real host measurements; encode totals contain blob stages.
"""
from collections.abc import Mapping
from dataclasses import fields, is_dataclass
import hashlib
import io
import json
import math
import os
from pathlib import Path
import time

from simulation_validation.evidence import checked_path

CODEC = 'lossless_support_ticket_arrays_v1'
TAG = '__support_ticket_array_v1__'
MAX_ARRAY_BYTES = 64 * 1024**2
MAX_LAYOUT_BYTES = 128 * 1024**2
_WALL = time.perf_counter_ns
_CPU = time.thread_time_ns


def bound_root(root):
    root = Path(root)
    owner = Path(os.environ['SIMULATION_VALIDATION_OUTPUT'])
    if (os.environ.get('INTEGRATED_SANDBOX') != '1' or not root.is_absolute()
            or root.resolve(strict=True) != root or owner.resolve(strict=True) != owner
            or not (root == owner or owner in root.parents)):
        raise ValueError('support diagnostic root outside bound isolated output')
    return root


class Codec:
    def __init__(self, root):
        self.root = bound_root(root)
        self.timings = {}
        self.blob_occurrences = self.blob_writes = self.blob_reuses = 0
        self.blob_written_bytes = 0

    def measured(self, name, call):
        wall, cpu = _WALL(), _CPU()
        try:
            return call()
        finally:
            row = self.timings.setdefault(name, dict(calls=0, wall_ns=0, thread_cpu_ns=0))
            row['calls'] += 1
            row['wall_ns'] += _WALL() - wall
            row['thread_cpu_ns'] += _CPU() - cpu

    def _array(self, value):
        import numpy as np
        if (value.dtype.hasobject or value.dtype.fields is not None
                or value.dtype.kind not in 'buif' or value.nbytes > MAX_ARRAY_BYTES):
            raise ValueError('unsupported or oversized support diagnostic array')
        def pack():
            stream = io.BytesIO()
            np.save(stream, value, allow_pickle=False)
            return stream.getvalue()
        raw = self.measured('array_npy_encode', pack)
        digest = self.measured('array_memory_sha256', lambda: hashlib.sha256(raw).hexdigest())
        path = self.root / ('support_array_' + digest + '.npy')
        ref = dict(path=str(path), sha256=digest)
        if path.is_symlink():
            raise ValueError('support array symlink forbidden')
        if path.exists():
            self.blob_reuses += 1
        else:
            def write():
                with path.open('xb') as stream:
                    stream.write(raw)
            self.measured('array_write', write)
            self.blob_writes += 1
            self.blob_written_bytes += len(raw)
        # Every reuse is checked against its actual content. No pointer-only
        # cache assumes that a shallow-frozen ticket owns immutable payloads.
        self.measured('array_readback_sha256', lambda: checked_path(ref))
        self.blob_occurrences += 1
        return {TAG: dict(file=ref, dtype=value.dtype.str, shape=list(value.shape),
            original_strides=list(value.strides), original_writeable=bool(value.flags.writeable))}

    def encode(self, value, *, ticket_arrays):
        import numpy as np
        from genpy import Message
        if isinstance(value, np.ndarray):
            if ticket_arrays:
                return self._array(value)
            return self.encode(value.tolist(), ticket_arrays=False)
        if isinstance(value, np.generic):
            return self.encode(value.item(), ticket_arrays=ticket_arrays)
        if isinstance(value, Message):
            stream = io.BytesIO()
            value.serialize(stream)
            raw = stream.getvalue()
            return dict(ros_message_type=value._type, ros_message_md5=value._md5sum,
                serialized_hex=raw.hex(), serialized_sha256=hashlib.sha256(raw).hexdigest())
        if is_dataclass(value) and not isinstance(value, type):
            return {field.name: self.encode(getattr(value, field.name), ticket_arrays=ticket_arrays)
                    for field in fields(value)}
        if isinstance(value, Mapping):
            if TAG in value:
                raise ValueError('reserved support array tag in original mapping')
            return {str(key): self.encode(item, ticket_arrays=ticket_arrays) for key, item in value.items()}
        if isinstance(value, (tuple, list)):
            return [self.encode(item, ticket_arrays=ticket_arrays) for item in value]
        if isinstance(value, float) and not math.isfinite(value):
            return dict(nonfinite=str(value))
        if value is None or type(value) in (str, int, float, bool):
            return value
        raise TypeError('unsupported support diagnostic value ' + type(value).__name__)

    def write_record(self, path, value):
        path = Path(path)
        if path.parent != self.root or path.is_symlink():
            raise ValueError('support record outside bound output root')
        # Values were already encoded exactly once; do not call recursive
        # plain() again. Keep the legacy JSON formatting for scalar subtrees.
        raw = self.measured('json_encode', lambda: (json.dumps(value, ensure_ascii=False,
            sort_keys=True, indent=2, allow_nan=False) + '\n').encode('utf-8'))
        def write():
            with path.open('xb') as stream:
                stream.write(raw)
        self.measured('json_write', write)
        # Retain write_new's literal byte readback as well as its independent
        # file SHA verification; neither check is replaced by a memory digest.
        def readback():
            if path.read_bytes() != raw:
                raise OSError('support diagnostic result readback differs')
        self.measured('json_byte_readback', readback)
        expected = self.measured('json_memory_sha256', lambda: hashlib.sha256(raw).hexdigest())
        ref = dict(path=str(path), sha256=expected)
        self.measured('json_readback_sha256', lambda: checked_path(ref))
        return ref

    def metrics(self):
        return dict(codec=CODEC, stages=self.timings, blob_occurrences=self.blob_occurrences,
            blob_writes=self.blob_writes, blob_reuses=self.blob_reuses,
            blob_written_bytes=self.blob_written_bytes,
            encode_totals_include_array_stages=True, timings_additive=False,
            file_write_is_not_fsync_or_device_latency=True,
            clock='actual host perf_counter_ns/thread_time_ns', hardware_connected=False)


def _restore_array(description, root):
    import numpy as np
    if set(description) != {'file', 'dtype', 'shape', 'original_strides', 'original_writeable'}:
        raise ValueError('support array metadata keys differ')
    root = bound_root(root)
    path = Path(description['file']['path'])
    digest = description['file']['sha256']
    if (path.parent != root or path.name != 'support_array_' + digest + '.npy'
            or path.is_symlink() or path.stat().st_size > MAX_ARRAY_BYTES + 65536):
        raise ValueError('support array reference outside bound root or size limit')
    shape, strides = description['shape'], description['original_strides']
    if (not isinstance(shape, list) or not isinstance(strides, list) or len(shape) != len(strides)
            or len(shape) > 32 or any(type(n) is not int or n < 0 for n in shape)
            or any(type(n) is not int for n in strides)
            or type(description['original_writeable']) is not bool):
        raise ValueError('support array layout invalid')
    array = np.load(checked_path(description['file']), allow_pickle=False)
    if (array.dtype.hasobject or array.dtype.fields is not None or array.dtype.kind not in 'buif'
            or array.dtype.str != description['dtype'] or list(array.shape) != shape
            or array.nbytes > MAX_ARRAY_BYTES):
        raise ValueError('support array actual dtype/shape differs')
    low = sum(min(0, (n-1)*s) for n, s in zip(shape, strides)) if array.size else 0
    high = sum(max(0, (n-1)*s) for n, s in zip(shape, strides)) if array.size else 0
    span = high-low+array.dtype.itemsize
    if span > MAX_LAYOUT_BYTES:
        raise ValueError('support array stride span exceeds bound')
    result = np.ndarray(shape=tuple(shape), dtype=array.dtype, strides=tuple(strides),
        buffer=bytearray(max(1, span)), offset=-low)
    result[...] = array
    if result.tobytes() != array.tobytes():
        raise ValueError('support array layout cannot retain exact element bytes')
    result.setflags(write=description['original_writeable'])
    return result


def materialize(value, root, *, legacy_json=False):
    """Read checked blobs; legacy view reconstructs the previous JSON values."""
    if isinstance(value, dict):
        if TAG in value:
            if set(value) != {TAG}:
                raise ValueError('mixed support array marker')
            array = _restore_array(value[TAG], root)
            return materialize(array.tolist(), root, legacy_json=True) if legacy_json else array
        return {key: materialize(item, root, legacy_json=legacy_json) for key, item in value.items()}
    if isinstance(value, list):
        return [materialize(item, root, legacy_json=legacy_json) for item in value]
    if legacy_json and isinstance(value, float) and not math.isfinite(value):
        return dict(nonfinite=str(value))
    return value


def read_record(path, *, legacy_json=False):
    path = Path(path)
    root = bound_root(path.parent)
    if path.is_symlink() or path.resolve(strict=True) != path:
        raise ValueError('support record path not canonical')
    record = json.loads(path.read_bytes())
    if record.get('schema') == 1:
        return record  # Existing evidence is never rewritten or reinterpreted.
    if record.get('schema') != 2 or record.get('diagnostic_codec') != CODEC:
        raise ValueError('unknown support diagnostic record schema')
    result = dict(record, ticket=materialize(record['ticket'], root, legacy_json=legacy_json))
    if legacy_json:
        result['schema'] = 1
        result.pop('diagnostic_codec')
    return result
