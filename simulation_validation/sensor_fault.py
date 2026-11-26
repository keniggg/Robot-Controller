"""Explicit, seeded sensor stress inputs; never a calibrated camera model.

Only measured depth pixels enter this transform. No object identity, geometry,
segmentation, task phase or simulator state is available to it. Original and
derived streams are recorded separately with unchanged source timestamps.
"""
import hashlib
import json
import math
from pathlib import Path
import time

import numpy as np

from .evidence import reference, write_new


FIELDS = frozenset(('schema', 'kind', 'seed', 'gaussian_sigma_m', 'dropout_fraction'))
OPTIONAL_FIELDS = frozenset(('dropout_block_size_px', 'dropout_hold_frames', 'active_until_frame'))


def validate(config):
    if (not FIELDS <= set(config) or set(config) - FIELDS - OPTIONAL_FIELDS
            or config['schema'] != 1
            or config['kind'] != 'uncalibrated_depth_stress'
            or type(config['seed']) is not int or not 0 <= config['seed'] < 2**32):
        raise ValueError('explicit bounded sensor stress configuration required')
    for key, maximum in (('gaussian_sigma_m', .005), ('dropout_fraction', .5)):
        value = config[key]
        if type(value) not in (int, float) or not math.isfinite(value) or not 0 <= value <= maximum:
            raise ValueError('invalid bounded sensor stress parameter: ' + key)
    if config['gaussian_sigma_m'] == config['dropout_fraction'] == 0:
        raise ValueError('use the unchanged sensor path for a clean baseline')
    for key, maximum in (('dropout_block_size_px', 64), ('dropout_hold_frames', 300)):
        value = config.get(key, 1)
        if type(value) is not int or not 1 <= value <= maximum:
            raise ValueError('invalid bounded sensor stress parameter: ' + key)
    if 'active_until_frame' in config:
        value = config['active_until_frame']
        if type(value) is not int or not 1 <= value <= 4502:
            raise ValueError('invalid bounded capture-frame stress window')
    return dict(config)


def _receipt(depth, result, dropout, config, frame_index, dropout_stream,
             random_stream='SeedSequence([seed, physical_capture_frame_index])'):
    valid = depth != 0
    digest = lambda a: hashlib.sha256(np.ascontiguousarray(a).tobytes()).hexdigest()
    row = dict(frame_index=frame_index, original_depth_sha256=digest(depth),
        derived_depth_sha256=digest(result), original_valid_pixels=int(valid.sum()),
        injected_dropout_pixels=int((valid & dropout).sum()),
        derived_valid_pixels=int((result != 0).sum()),
        changed_pixels=int((result != depth).sum()),
        seed=config['seed'], random_stream=random_stream,
        dropout_block_size_px=config.get('dropout_block_size_px', 1),
        dropout_hold_frames=config.get('dropout_hold_frames', 1),
        dropout_random_stream=dropout_stream,
        calibration_claimed=False, object_truth_used=False)
    if 'active_until_frame' in config:
        row.update(active_until_frame=config['active_until_frame'],
                   stress_active=frame_index < config['active_until_frame'])
    return row


def derive_depth(depth, scale, config, frame_index):
    config = validate(config)
    if (depth.dtype != np.uint16 or depth.ndim != 2 or not math.isfinite(scale)
            or scale <= 0 or type(frame_index) is not int or frame_index < 0):
        raise ValueError('invalid original depth or frame identity')
    if 'active_until_frame' in config and frame_index >= config['active_until_frame']:
        # The schedule is defined only by the original capture index. It has
        # no task/target/arrival input and cannot renew a clock or fill holes.
        result = depth.copy()
        return result, _receipt(depth, result, np.zeros(depth.shape, dtype=bool),
            config, frame_index, 'inactive after declared capture-frame window',
            random_stream='not sampled outside declared capture-frame window')
    # A rejected/missing frame cannot shift the RNG of any later source frame.
    rng = np.random.default_rng(np.random.SeedSequence([config['seed'], frame_index]))
    noise = rng.normal(0., config['gaussian_sigma_m'], depth.shape)
    block = config.get('dropout_block_size_px', 1)
    hold = config.get('dropout_hold_frames', 1)
    if block == hold == 1:
        # Keep the already recorded independent-pixel experiments byte exact.
        dropout = rng.random(depth.shape) < config['dropout_fraction']
        dropout_stream = 'original per-frame stream after Gaussian sampling'
    else:
        # Fixed sensor-grid correlation, not target/phase-conditioned masking.
        # A source-frame bucket is stable even when delivery skips frames.
        dropout_rng = np.random.default_rng(np.random.SeedSequence(
            [config['seed'], 0xD0, frame_index // hold]))
        offset = dropout_rng.integers(0, block, 2)
        rows, cols = ((length + int(shift) + block - 1) // block
                      for length, shift in zip(depth.shape, offset))
        coarse = dropout_rng.random((rows, cols)) < config['dropout_fraction']
        expanded = np.repeat(np.repeat(coarse, block, axis=0), block, axis=1)
        y, x = map(int, offset)
        dropout = expanded[y:y+depth.shape[0], x:x+depth.shape[1]]
        dropout_stream = 'SeedSequence([seed, 0xD0, physical_capture_frame_index // hold])'
    valid = depth != 0
    units = np.rint((depth.astype(np.float64)*scale + noise)/scale)
    invalid = ~valid | dropout | (units <= 0) | (units > np.iinfo(np.uint16).max)
    result = np.where(invalid, 0, units).clip(0, np.iinfo(np.uint16).max).astype(np.uint16)
    row = _receipt(depth, result, dropout, config, frame_index, dropout_stream)
    return result, row


class SensorFault:
    def __init__(self, config_path, output, run_id):
        self.config = validate(json.loads(Path(config_path).read_bytes()))
        self.output = Path(output); self.output.mkdir()
        self.run_id = run_id
        self.calls = self.transform_ns = 0
        self.last_frame = -1
        write_new(self.output/'configuration.json', dict(configuration=self.config,
            configuration_source=reference(config_path), implementation=reference(__file__),
            scope='uncalibrated seeded sensor stress; no physics or gate changes',
            timestamps_preserved=True, original_stream='../public_sensor_stream',
            derived_stream='../derived_sensor_stream', display='ideal render; algorithm consumes explicitly derived depth'))

    def apply(self, packet, frame_index):
        if packet is None:
            return None
        arrays, meta = packet
        if meta['run_id'] != self.run_id or frame_index <= self.last_frame:
            raise ValueError('sensor fault run/frame identity mismatch')
        tick = time.perf_counter_ns()
        depth, row = derive_depth(arrays['depth_raw'], meta['camera']['depth_scale'], self.config, frame_index)
        derived = dict(arrays, depth_raw=depth)
        derived_meta = dict(meta)
        # Archive-container hash is renewed by SensorStream, never copied from
        # an archive whose pixels have changed. Source time/identity stay exact.
        derived_meta.pop('arrays_sha256', None)
        row.update(run_id=self.run_id, source_stamp_ns=meta['stamp_ns'], sequence=meta['sequence'],
                   simulation_time_sec=meta['simulation_time_sec'])
        self.transform_ns += time.perf_counter_ns()-tick
        with (self.output/'events.jsonl').open('a') as stream:
            stream.write(json.dumps(row, allow_nan=False)+'\n')
        self.calls += 1; self.last_frame = frame_index
        return derived, derived_meta

    def metrics(self):
        return dict(frames=self.calls, transform_sec=self.transform_ns/1e9,
            configuration=self.config, calibrated=False, object_truth_used=False)
