"""Offline visual perturbations: measured masks have a strict local scope.

This module accepts observations only; object poses, target GT masks and contact
truth are deliberately absent. All outputs own their arrays. Sensitivity knobs
are hypotheses, never calibrated D405 noise/error parameters.
"""
from dataclasses import dataclass
from typing import Optional
import hashlib
import json
from pathlib import Path
from collections import deque
import math
import numpy as np


def _finite(value, name, minimum=0.):
    if isinstance(value, (bool, np.bool_)) or not isinstance(value, (int, float, np.number)) or not np.isfinite(value) or value < minimum:
        raise ValueError(name + '_invalid')
    return float(value)


def _prob(value, name):
    value = _finite(value, name)
    if value > 1.:
        raise ValueError(name + '_invalid')
    return value


def _integer(value, name, minimum=0):
    if isinstance(value, bool) or not isinstance(value, (int, np.integer)) or value < minimum:
        raise ValueError(name + '_invalid')
    return int(value)


def _observation(rgb, depth_m):
    rgb, depth_m = np.asarray(rgb), np.asarray(depth_m)
    if rgb.dtype != np.uint8 or rgb.ndim != 3 or rgb.shape[2] != 3:
        raise ValueError('rgb_uint8_HWC_required')
    if depth_m.ndim != 2 or rgb.shape[:2] != depth_m.shape or depth_m.dtype.kind != 'f':
        raise ValueError('depth_float_meters_matching_rgb_required')
    if not np.isfinite(depth_m).all() or np.any(depth_m < 0.):
        raise ValueError('depth_nonnegative_finite_meters_required')
    return rgb.copy(), depth_m.copy()


@dataclass(frozen=True)
class EmpiricalTemplate:
    loss_mask: np.ndarray
    support_mask: np.ndarray
    camera_signature: str
    condition_id: str
    source_path: str
    source_sha256: str
    source_domain: str = 'rectified_unfiltered'
    model_scope: str = 'measured_condition_local'

    def __post_init__(self):
        loss = np.array(self.loss_mask, dtype=bool, copy=True)
        support = np.array(self.support_mask, dtype=bool, copy=True)
        if loss.ndim != 2 or loss.shape != support.shape or not support.any() or np.any(loss & ~support):
            raise ValueError('empirical_loss_must_be_within_explicit_support')
        if self.source_domain not in ('rectified_unfiltered', 'rectified_processed'):
            raise ValueError('unsupported_empirical_domain')
        if not all(isinstance(x, str) and x for x in [self.camera_signature, self.condition_id, self.source_path]):
            raise ValueError('empirical_source_binding_required')
        if len(self.source_sha256) != 64 or any(c not in '0123456789abcdef' for c in self.source_sha256):
            raise ValueError('empirical_source_hash_required')
        loss.setflags(write=False)
        support.setflags(write=False)
        object.__setattr__(self, 'loss_mask', loss)
        object.__setattr__(self, 'support_mask', support)


def apply_spatial(rgb, depth_m, config, frame_id, support_mask=None,
                  empirical_template: Optional[EmpiricalTemplate] = None,
                  camera_signature=None, condition_id=None):
    """Return rgb/depth/support/missing and a complete provenance dictionary.

    Config modes: ideal, empirical_mask_replay, parameter_sensitivity.
    Empirical mode replays a concrete same-raster mask; it does not estimate a
    scene-independent dropout probability or inject an absolute-error model.
    """
    allowed = {'mode', 'seed', 'depth_noise_sigma_m', 'dropout_probability',
               'outlier_probability', 'outlier_offset_m', 'edge_dropout_probability',
               'edge_threshold_m', 'block_size_px'}
    if set(config) - allowed:
        raise ValueError('unknown_spatial_configuration_keys')
    mode = config.get('mode', 'ideal')
    if mode not in ['ideal', 'empirical_mask_replay', 'parameter_sensitivity']:
        raise ValueError('spatial_mode_invalid')
    seed = _integer(config.get('seed', 0), 'seed')
    frame_id = _integer(frame_id, 'frame_id')
    sigma = _finite(config.get('depth_noise_sigma_m', 0.), 'depth_noise_sigma_m')
    dropout = _prob(config.get('dropout_probability', 0.), 'dropout_probability')
    outlier = _prob(config.get('outlier_probability', 0.), 'outlier_probability')
    offset = _finite(config.get('outlier_offset_m', 0.), 'outlier_offset_m')
    edge_dropout = _prob(config.get('edge_dropout_probability', 0.), 'edge_dropout_probability')
    edge_threshold = _finite(config.get('edge_threshold_m', .01), 'edge_threshold_m')
    block = _integer(config.get('block_size_px', 1), 'block_size_px', 1)
    if mode != 'parameter_sensitivity' and any([sigma, dropout, outlier, edge_dropout]):
        raise ValueError('hypothesis_parameters_require_parameter_sensitivity_mode')
    rgb_out, out = _observation(rgb, depth_m)
    support = np.ones(out.shape, bool) if support_mask is None else np.asarray(support_mask)
    if support.dtype != bool or support.shape != out.shape:
        raise ValueError('explicit_support_boolean_matching_depth_required')
    support = support.copy()
    source = {'kind': 'ideal_simulation', 'parameter_sources': {}}
    empirical_loss = np.zeros(out.shape, bool)
    if mode == 'empirical_mask_replay':
        t = empirical_template
        if not isinstance(t, EmpiricalTemplate):
            raise ValueError('bound_empirical_template_required')
        if out.shape != t.loss_mask.shape:
            raise ValueError('empirical_raster_mismatch_no_resize_allowed')
        if camera_signature != t.camera_signature or condition_id != t.condition_id:
            raise ValueError('empirical_camera_or_condition_mismatch')
        support &= t.support_mask
        empirical_loss = t.loss_mask & support
        source = {'kind': 'measured_condition_local', 'condition_id': t.condition_id,
                  'camera_signature': t.camera_signature, 'source_path': t.source_path,
                  'source_sha256': t.source_sha256, 'source_domain': t.source_domain,
                  'scope_warning': 'specific historical scene/raster only; not a distance/material/error model'}
    elif empirical_template is not None:
        raise ValueError('empirical_template_requires_explicit_replay_mode')
    before_positive = (out > 0.) & support
    out[~support] = 0.
    if mode == 'empirical_mask_replay':
        out[empirical_loss] = 0.
    elif mode == 'parameter_sensitivity':
        rng = np.random.default_rng(np.random.SeedSequence([seed, frame_id]))
        source = {'kind': 'assumed_parameter_sensitivity', 'parameter_sources':
                  {k: 'hypothesis_not_D405_calibration' for k in config if k not in ('mode', 'seed')}}
        if sigma:
            out[before_positive] += rng.normal(0., sigma, int(before_positive.sum()))
            np.maximum(out, 0., out=out)
        if outlier:
            selection = (rng.random(out.shape) < outlier) & before_positive
            out[selection] += offset
        if dropout:
            bh, bw = math.ceil(out.shape[0]/block), math.ceil(out.shape[1]/block)
            loss = rng.random((bh, bw)) < dropout
            loss = np.repeat(np.repeat(loss, block, axis=0), block, axis=1)[:out.shape[0], :out.shape[1]]
            out[loss & support] = 0.
        if edge_dropout:
            # Edges use the supplied observed depth, never a hidden target mask.
            original = np.asarray(depth_m)
            edge = np.zeros(out.shape, bool)
            vertical = (original[1:] > 0.) & (original[:-1] > 0.) & (np.abs(np.diff(original, axis=0)) > edge_threshold)
            horizontal = (original[:, 1:] > 0.) & (original[:, :-1] > 0.) & (np.abs(np.diff(original, axis=1)) > edge_threshold)
            edge[1:] |= vertical
            edge[:-1] |= vertical
            edge[:, 1:] |= horizontal
            edge[:, :-1] |= horizontal
            out[edge & support & (rng.random(out.shape) < edge_dropout)] = 0.
    missing = support & (out == 0.)
    provenance = {'mode': mode, 'seed': seed, 'frame_id': frame_id,
                  'config': dict(config), 'source': source, 'depth_unit': 'm',
                  'support_pixels': int(support.sum()), 'structural_unsupported_pixels': int((~support).sum()),
                  'missing_within_support_pixels': int(missing.sum()),
                  'new_missing_within_support_pixels': int((before_positive & (out == 0.)).sum()),
                  'input_depth_sha256': hashlib.sha256(np.ascontiguousarray(depth_m).tobytes()).hexdigest(),
                  'input_unchanged': True, 'uses_hidden_ground_truth': False}
    return {'rgb': rgb_out, 'depth_m': out, 'support_mask': support,
            'missing_mask': missing, 'provenance': provenance}


class TemporalDegrader:
    """Seeded hypothesis communication model with explicit absent observations.

    process() is called in acquisition order. Delivery order and clocks are
    recorded separately; callers may queue returned packets by delivery_sim.
    No wall-clock sleep or device operations are performed.
    """
    def __init__(self, config):
        allowed = {'seed', 'drop_probability', 'repeat_probability', 'delay_s',
                   'delay_jitter_s', 'depth_lag_frames'}
        if set(config) - allowed:
            raise ValueError('unknown_temporal_configuration_keys')
        self.config = dict(config)
        self.seed = _integer(config.get('seed', 0), 'seed')
        self.drop = _prob(config.get('drop_probability', 0.), 'drop_probability')
        self.repeat = _prob(config.get('repeat_probability', 0.), 'repeat_probability')
        self.delay = _finite(config.get('delay_s', 0.), 'delay_s')
        self.jitter = _finite(config.get('delay_jitter_s', 0.), 'delay_jitter_s')
        self.lag = _integer(config.get('depth_lag_frames', 0), 'depth_lag_frames')
        self.history = deque(maxlen=self.lag + 1)
        self.observation_shape = None
        self.previous_packet = None
        self.last_frame_id = -1
        self.last_acquisition_sim = -np.inf

    def process(self, frame_id, acquisition_sim, rgb, depth_m):
        frame_id = _integer(frame_id, 'frame_id')
        acquisition_sim = _finite(acquisition_sim, 'acquisition_sim')
        if frame_id <= self.last_frame_id or acquisition_sim <= self.last_acquisition_sim:
            raise ValueError('strictly_increasing_acquisitions_required')
        rgb, depth = _observation(rgb, depth_m)
        if self.observation_shape is not None and rgb.shape != self.observation_shape:
            raise ValueError('temporal_camera_raster_changed')
        self.observation_shape = rgb.shape
        self.last_frame_id, self.last_acquisition_sim = frame_id, acquisition_sim
        self.history.append({'frame_id': frame_id, 'acquisition_sim': acquisition_sim,
                             'rgb': rgb, 'depth_m': depth})
        rng = np.random.default_rng(np.random.SeedSequence([self.seed, frame_id, 927]))
        delay = max(0., self.delay + (rng.uniform(-self.jitter, self.jitter) if self.jitter else 0.))
        delivery = acquisition_sim + delay
        repeated = False
        dropped = rng.random() < self.drop
        image_src = self.history[-1]
        depth_src = self.history[-1-self.lag] if len(self.history) > self.lag else None
        if not dropped and self.previous_packet is not None and rng.random() < self.repeat:
            image_src = self.previous_packet['image_src']
            depth_src = self.previous_packet['depth_src']
            repeated = True
        present = not dropped
        out = {'frame_id': frame_id, 'present': present,
               'source_frame_id': image_src['frame_id'] if present else None,
               'depth_source_frame_id': depth_src['frame_id'] if present and depth_src else None,
               'acquisition_sim': image_src['acquisition_sim'] if present else None,
               'requested_acquisition_sim': acquisition_sim, 'delivery_sim': delivery,
               'frame_age': delivery - image_src['acquisition_sim'] if present else None,
               'depth_acquisition_sim': depth_src['acquisition_sim'] if present and depth_src else None,
               'depth_frame_age': delivery - depth_src['acquisition_sim'] if present and depth_src else None,
               'depth_present': bool(present and depth_src),
               'repeated': repeated, 'reason': 'dropped' if dropped else ('repeated' if repeated else 'new'),
               'rgb': image_src['rgb'].copy() if present else None,
               'depth_m': depth_src['depth_m'].copy() if present and depth_src else None,
               'seed': self.seed, 'config': dict(self.config),
               'parameter_source': 'assumed_parameter_sensitivity',
               'time_domain': 'simulation_seconds', 'uses_hidden_ground_truth': False}
        if present:
            self.previous_packet = {'image_src': image_src, 'depth_src': depth_src}
        return out


def load_empirical_template(index_path, condition_id, frame_id):
    """Load a specific immutable bank entry and verify its payload hash.

    No fallback to another condition, raster, or processing domain is allowed.
    Historical source hashes are retained even if originals are offline.
    """
    index_path = Path(index_path)
    index = json.loads(index_path.read_text())
    if index.get('scope') != 'measured_condition_local' or index.get('source_domain') != 'rectified_unfiltered':
        raise ValueError('unsupported_mask_bank_scope_or_domain')
    matches = [x for x in index['templates'] if x['condition_id'] == condition_id and str(x['frame_id']) == str(frame_id)]
    if len(matches) != 1:
        raise ValueError('empirical_condition_frame_not_uniquely_available')
    entry = matches[0]
    path = (index_path.parent / entry['template_path']).resolve()
    if index_path.parent.resolve() not in path.parents:
        raise ValueError('empirical_template_path_outside_bank')
    if hashlib.sha256(path.read_bytes()).hexdigest() != entry['template_sha256']:
        raise ValueError('empirical_template_payload_hash_mismatch')
    support_path = (index_path.parent / index['support_path']).resolve()
    if index_path.parent.resolve() not in support_path.parents:
        raise ValueError('empirical_support_path_outside_bank')
    if hashlib.sha256(support_path.read_bytes()).hexdigest() != index['support_sha256']:
        raise ValueError('empirical_support_payload_hash_mismatch')
    with np.load(path, allow_pickle=False) as a, np.load(support_path, allow_pickle=False) as b:
        loss, support = a['loss_mask'].copy(), a['support_mask'].copy()
        if not np.array_equal(support, b['depth_support_mask']):
            raise ValueError('empirical_support_binding_mismatch')
    if list(support.shape) != index['output_shape'] or int(support.sum()) != index['support_pixel_count']:
        raise ValueError('empirical_support_shape_or_count_mismatch')
    return EmpiricalTemplate(loss, support, index['camera_signature'], condition_id,
                             entry['source_path'], entry['source_sha256'],
                             source_domain=index['source_domain'])
