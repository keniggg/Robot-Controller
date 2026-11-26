"""Immutable, sensor-only frames for offline original-algorithm diagnostics.

Recording cadence is not a claim of production sensor timing or a live task.
No model, object truth, segmentation mask or action authority is exported.
"""
import json
import hashlib
from pathlib import Path
import time

from .evidence import reference, write_new
from .unknown_packet import load_packet


class SensorStream:
    def __init__(self, directory, run_id):
        self.directory = Path(directory)
        self.directory.mkdir()
        self.run_id = run_id
        self.count = self.rejected = self.io_ns = 0
        self.last_time = None
        from .sensor_stream_storage_policy import selected_policy
        self.storage_policy = selected_policy()
        from .sensor_stream_codec_policy import selected_policy as selected_codec
        self.codec = selected_codec()
        if self.storage_policy is not None and self.codec is not None:
            raise ValueError('codec and hardlink policies cannot be combined')
        self.codec_frames = self.codec_bytes = self.codec_write_ns = 0
        self.codec_digest = hashlib.sha256()
        self.storage_counts = dict(materialized=0, reused=0, reused_bytes=0, completed_originals=0,
                                   fallback_reasons={})

    def append(self, packet, *, simulation_time, cycle, frame_index, reuse_archive=None):
        tick = time.perf_counter_ns()
        if cycle != 0 or (self.last_time is not None and simulation_time <= self.last_time):
            raise ValueError('sensor stream requires one cycle and advancing physical sample times')
        row = dict(frame_index=frame_index, cycle=cycle, simulation_time_sec=simulation_time,
                   packet=None, rejection=None)
        if self.storage_policy is not None:
            self.storage_policy.assert_current()
        proof = event = None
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
            reused, reason, source = False, 'policy_disabled', None
            if self.storage_policy is not None:
                reused, reason, source = self.storage_policy.try_link(directory,arrays,metadata,reuse_archive)
            written_ns = None
            if not reused:
                if self.codec is None:
                    np.savez_compressed(directory / 'sensor.npz', **arrays)
                else:
                    written_ns = self.codec.write_npz(directory / 'sensor.npz', arrays)
            metadata = dict(metadata, arrays_sha256=reference(directory / 'sensor.npz')['sha256'])
            write_new(directory / 'sensor.json', metadata)
            loaded = load_packet(directory)
            row['packet'] = reference(directory / 'sensor.json')
            if self.codec is not None:
                self.codec.verify_readback(arrays, metadata, loaded)
                archive_ref = reference(directory/'sensor.npz')
                codec_event = dict(schema=1,frame_index=frame_index,simulation_time_sec=simulation_time,
                    policy_record=self.codec.record_ref,archive=archive_ref,metadata=row['packet'],
                    codec='zip_deflate',compression_level=1,required_packet_readback_completed=True,
                    algorithm_array_bytes_unchanged=True,source_stamps_changed=False,
                    archive_container_bytes_may_differ=True,physical_steps=0,
                    write_wall_sec=written_ns/1e9)
                raw=(json.dumps(codec_event,allow_nan=False)+'\n').encode()
                with (self.directory/'codec_events.jsonl').open('ab') as log:
                    if log.write(raw)!=len(raw):raise OSError('partial codec event write')
                self.codec_digest.update(raw)
                self.codec_frames += 1
                self.codec_bytes += (directory/'sensor.npz').stat().st_size
                self.codec_write_ns += written_ns
            if self.storage_policy is not None:
                if reused:
                    self.storage_policy.verify_readback(directory,arrays,metadata,reuse_archive,loaded)
                else:
                    self.storage_policy.assert_current()
                proof = self.storage_policy.completed(directory,arrays,metadata,loaded)
                counts = self.storage_counts
                counts['reused' if reused else 'materialized'] += 1
                counts['completed_originals'] += int(proof is not None)
                if reused:
                    counts['reused_bytes'] += (directory/'sensor.npz').stat().st_size
                else:
                    reasons = counts['fallback_reasons']; reasons[reason] = reasons.get(reason,0)+1
                event = dict(schema=1,frame_index=frame_index,simulation_time_sec=simulation_time,
                    mode='same_capture_hardlink' if reused else 'materialized',reason=reason,
                    policy_record=self.storage_policy.record_ref,original_archive=source,
                    archive=reference(directory/'sensor.npz'),metadata=row['packet'],
                    required_packet_readback_completed=True,source_stamps_changed=False,
                    sensor_bytes_changed=False,physical_steps=0)
        with (self.directory / 'frames.jsonl').open('a') as stream:
            stream.write(json.dumps(row, allow_nan=False) + '\n')
        if event is not None:
            with (self.directory / 'storage_reuse.jsonl').open('a') as stream:
                stream.write(json.dumps(event,allow_nan=False)+'\n')
        self.count += 1
        self.last_time = simulation_time
        self.io_ns += time.perf_counter_ns() - tick
        return proof

    def metrics(self):
        value = dict(frames=self.count, rejected_frames=self.rejected, record_io_sec=self.io_ns / 1e9,
                    scope='offline sensor-only recording; not production cadence or task execution',
                    index=reference(self.directory / 'frames.jsonl') if self.count else None)
        if self.storage_policy is not None:
            value['storage_policy'] = dict(policy_record=self.storage_policy.record_ref,
                implementation=self.storage_policy.record['policy'],**self.storage_counts,
                required_packet_readback_preserved=True,sensor_or_clock_modified=False,
                events=reference(self.directory/'storage_reuse.jsonl') if (self.directory/'storage_reuse.jsonl').exists() else None)
        if self.codec is not None:
            value['storage_codec'] = dict(policy_record=self.codec.record_ref,
                implementation=self.codec.record['policy'],compression_level=1,
                frames=self.codec_frames,archive_bytes=self.codec_bytes,write_wall_sec=self.codec_write_ns/1e9,
                required_packet_readback_preserved=True,container_bytes_may_differ=True,
                events=dict(path=str(self.directory/'codec_events.jsonl'),sha256=self.codec_digest.hexdigest())
                    if self.codec_frames else None)
        return value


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
