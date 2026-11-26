"""Immutable, sensor-only frames for offline original-algorithm diagnostics.

Recording cadence is not a claim of production sensor timing or a live task.
No model, object truth, segmentation mask or action authority is exported.
"""
from dataclasses import dataclass
import errno
import json
import os
from pathlib import Path
import stat
import time

from .evidence import canonical, reference, write_new
from .unknown_packet import ARRAY_KEYS, load_packet


@dataclass(frozen=True)
class _FrameSeal:
    owner: object
    frame_index: int
    cycle: int
    simulation_time: float
    stream_count: int
    directory: Path
    metadata_sha256: str
    archive_sha256: str
    archive_identity: tuple
    metadata_bytes: bytes
    arrays: dict


def _regular_identity(path):
    """A seal never follows a replaced symlink or non-canonical source path."""
    path = Path(path)
    if path.absolute() != path.resolve(strict=True):
        raise ValueError('sealed sensor source path is not canonical')
    value = path.lstat()
    if not stat.S_ISREG(value.st_mode):
        raise ValueError('sealed sensor source is not a regular file')
    return value.st_dev, value.st_ino, value.st_size, value.st_mtime_ns


def _metadata_bytes(metadata):
    # append always renews the archive hash; it is not source identity.
    return canonical({k: v for k, v in metadata.items() if k != 'arrays_sha256'})


class SensorStream:
    def __init__(self, directory, run_id):
        self.directory = Path(directory)
        self.directory.mkdir()
        self.run_id = run_id
        self.count = self.rejected = self.io_ns = 0
        self.last_time = None
        self._last_seal = None
        self._reuse_attempts = self._reused_frames = 0

    def _reuse_npz(self, seal, arrays, metadata, target, *, simulation_time, cycle, frame_index):
        """Only a live same-frame seal can supply an archive; never a cache."""
        if (type(seal) is not _FrameSeal or not isinstance(seal.owner, SensorStream)
                or seal.owner._last_seal is not seal
                or seal.owner.count != seal.stream_count
                or seal.owner.last_time != seal.simulation_time):
            raise ValueError('sensor archive seal is invalid or no longer current')
        directory = seal.owner.directory / ('frame_%06d' % seal.frame_index)
        if directory.absolute() != seal.directory or directory.resolve(strict=True) != seal.directory:
            raise ValueError('sealed sensor directory changed')
        source = directory / 'sensor.npz'
        meta_path = directory / 'sensor.json'
        _regular_identity(meta_path)
        if (_regular_identity(source) != seal.archive_identity
                or reference(meta_path)['sha256'] != seal.metadata_sha256
                or reference(source)['sha256'] != seal.archive_sha256):
            raise ValueError('sealed sensor source bytes changed')
        # Frame/cycle are not packet metadata. Compare them separately, with
        # exact types so an unrelated frame cannot alias True/1 or 0/False.
        if (type(frame_index) is not int or frame_index != seal.frame_index
                or type(cycle) is not int or cycle != seal.cycle
                or simulation_time != seal.simulation_time
                or _metadata_bytes(metadata) != seal.metadata_bytes):
            return False
        if set(arrays) != ARRAY_KEYS or set(seal.arrays) != ARRAY_KEYS:
            return False
        import numpy as np
        for key in ARRAY_KEYS:
            left, right = arrays[key], seal.arrays[key]
            if (not isinstance(left, np.ndarray) or left.dtype != right.dtype
                    or left.shape != right.shape
                    or memoryview(np.ascontiguousarray(left)).cast('B')
                    != memoryview(np.ascontiguousarray(right)).cast('B')):
                return False
        try:
            os.link(source, target, follow_symlinks=False)
        except OSError as exc:
            unsupported = {errno.EXDEV, errno.EPERM, errno.EACCES, errno.ENOSYS, errno.EOPNOTSUPP}
            if exc.errno not in unsupported or target.exists() or target.is_symlink():
                raise
            return False
        if (_regular_identity(source) != seal.archive_identity
                or _regular_identity(target) != seal.archive_identity):
            raise ValueError('sealed sensor source changed during link')
        return True

    def append(self, packet, *, simulation_time, cycle, frame_index, seal=False, reuse_from=None):
        """Default append is unchanged; opt-in seals live for one source frame."""
        tick = time.perf_counter_ns()
        if cycle != 0 or (self.last_time is not None and simulation_time <= self.last_time):
            raise ValueError('sensor stream requires one cycle and advancing physical sample times')
        if seal and (type(frame_index) is not int or frame_index < 0
                     or type(cycle) is not int or reuse_from is not None):
            raise ValueError('seal requires an original integral frame/cycle')
        self._last_seal = None
        row = dict(frame_index=frame_index, cycle=cycle, simulation_time_sec=simulation_time,
                   packet=None, rejection=None)
        if packet is None:
            row['rejection'] = 'optical_input_not_qualified'
            self.rejected += 1
        else:
            import numpy as np
            arrays, metadata = packet
            if metadata['run_id'] != self.run_id or metadata['simulation_time_sec'] != simulation_time:
                raise ValueError('sensor stream identity/time differs from physical capture')
            directory = self.directory / ('frame_%06d' % frame_index)
            directory.mkdir()
            reused = False
            if reuse_from is not None:
                reused = self._reuse_npz(reuse_from, arrays, metadata, directory / 'sensor.npz',
                    simulation_time=simulation_time, cycle=cycle, frame_index=frame_index)
            if not reused:
                np.savez_compressed(directory / 'sensor.npz', **arrays)
            archive_sha256 = reference(directory / 'sensor.npz')['sha256']
            if reused and archive_sha256 != reuse_from.archive_sha256:
                raise ValueError('linked sensor source digest changed')
            metadata = dict(metadata, arrays_sha256=archive_sha256)
            write_new(directory / 'sensor.json', metadata)
            checked_metadata, checked_arrays = load_packet(directory)
            row['packet'] = reference(directory / 'sensor.json')
        with (self.directory / 'frames.jsonl').open('a') as stream:
            stream.write(json.dumps(row, allow_nan=False) + '\n')
        self.count += 1
        self.last_time = simulation_time
        if packet is not None and reuse_from is not None:
            self._reuse_attempts += 1
            self._reused_frames += int(reused)
        if packet is not None and seal:
            # Retain the arrays returned by the ORIGINAL mandatory load_packet.
            # No second decode or whole-array copy is made for this seal.
            for value in checked_arrays.values():
                value.setflags(write=False)
            self._last_seal = _FrameSeal(self, frame_index, cycle, simulation_time,
                self.count, directory.resolve(strict=True), row['packet']['sha256'],
                archive_sha256, _regular_identity(directory / 'sensor.npz'),
                _metadata_bytes(checked_metadata), checked_arrays)
        self.io_ns += time.perf_counter_ns() - tick
        return self._last_seal

    def metrics(self):
        result = dict(frames=self.count, rejected_frames=self.rejected, record_io_sec=self.io_ns / 1e9,
                      scope='offline sensor-only recording; not production cadence or task execution',
                      index=reference(self.directory / 'frames.jsonl') if self.count else None)
        if self._reuse_attempts:
            result['same_frame_npz_reuse'] = dict(completed_attempts=self._reuse_attempts,
                reused=self._reused_frames, original_compression_fallbacks=self._reuse_attempts-self._reused_frames)
        return result


def load_stream(directory):
    """Reject mixed runs, rewritten timestamps, duplicate frames and private paths."""
    root = Path(directory).resolve(strict=True)
    rows = [json.loads(line) for line in (root / 'frames.jsonl').read_text().splitlines()]
    if not rows:
        raise ValueError('empty sensor stream')
    run_id = last_stamp = last_time = last_sequence = None
    for number, row in enumerate(rows):
        if row['frame_index'] != number or row['cycle'] != 0:
            raise ValueError('non-contiguous or mixed-cycle sensor stream')
        current = row['simulation_time_sec']
        if last_time is not None and current <= last_time:
            raise ValueError('sensor time did not advance')
        if row['packet'] is None:
            raise ValueError('recorded optical rejection at frame %d' % number)
        path = Path(row['packet']['path']).resolve(strict=True)
        if path != root / ('frame_%06d' % number) / 'sensor.json' or reference(path) != row['packet']:
            raise ValueError('packet path or digest differs from immutable stream')
        metadata, arrays = load_packet(path.parent)
        if run_id is None:
            run_id = metadata['run_id']
        if metadata['run_id'] != run_id or metadata['simulation_time_sec'] != current:
            raise ValueError('mixed sensor identity/time')
        if last_stamp is not None:
            if (metadata['stamp_ns'] <= last_stamp or metadata['sequence'] < last_sequence
                    or abs((metadata['stamp_ns'] - last_stamp) - round((current-last_time)*1e9)) > 1):
                raise ValueError('sensor epoch, sequence or source clock changed')
        last_stamp, last_time, last_sequence = metadata['stamp_ns'], current, metadata['sequence']
        yield row, metadata, arrays
