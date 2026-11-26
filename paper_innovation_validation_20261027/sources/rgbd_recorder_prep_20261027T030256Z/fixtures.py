"""Explicit SIMULATED input fixtures, never hardware data or filter replay."""
import base64
import hashlib
import io
import json
from pathlib import Path
import struct
import zlib

import numpy as np
from evidence import owner_evidence
from frames import PLANES, digest, image_message
from frozen_helpers import legacy, upstream


def fixture(index=0, shape=(3, 4), unit=.00037, mode='unknown', preset='high_accuracy', with_evidence=True):
    h, w = shape
    native = np.resize(np.array([0, 1, 299, 300, 20000, 20001, 65535], np.uint16), h*w).reshape(h, w)
    color = np.arange(h*w*3, dtype=np.uint8).reshape(h, w, 3)
    aligned = np.roll(native, 1, axis=1)
    rect = np.zeros((h+1, w+2), np.uint16)
    rect[1:, 1:w+1] = aligned
    rgb = np.zeros((h+1, w+2, 3), np.uint8)
    rgb[1:, 1:w+1] = color
    processed = rect.copy()
    valid = processed > 0
    processed[valid] = np.minimum(processed[valid].astype(np.uint32)+2, 65535).astype(np.uint16)
    domain = np.zeros(rect.shape, bool); domain[1:, 1:w+1] = True
    native_k = dict(width=w, height=h, fx=100., fy=101., cx=(w-1)/2., cy=(h-1)/2.,
                    model='inverse_brown_conrady', coeffs=[.01, -.01, .001, 0., 0.])
    depth_k = dict(native_k, fx=80., model='brown_conrady', coeffs=[0.]*5)
    rect_k = dict(native_k, width=w+2, height=h+1, cx=native_k['cx']+1, cy=native_k['cy']+1,
                  model='none', coeffs=[0.]*5)
    arrays = dict(color_native=color, depth_native=native, depth_aligned_unfiltered=aligned,
                  depth_rectified_unfiltered=rect, rgb=rgb, depth_processed=processed)
    source_stamp = 1792807897584093093 + index*66666667
    raw_frames = {s: dict(present=True, frame_number=(100 if s == 'color' else 200)+index,
        device_timestamp_ms=1000.+index*1000./15., timestamp_domain='SIMULATED_time', stream_fps=15.)
        for s in ('color', 'depth')}
    identity = {'stamp': source_stamp, 'activation': 'SIMULATED_camera_activation',
                'frames': {k: v['frame_number'] for k, v in raw_frames.items()}}
    capture_id = digest(json.dumps(identity, sort_keys=True).encode())
    profile = dict(source='realsense_active_profile', sdk_version='SIMULATED_no_SDK',
        device={'name': 'SIMULATED_fixture'}, color_intrinsics=native_k, native_depth_intrinsics=depth_k,
        geometry_intrinsics=rect_k, alignment={'enabled': True, 'target_stream': 'color'},
        depth_scale_m_per_unit=unit, depth_scale_source='sdk_depth_sensor',
        depth_to_color_extrinsics=dict(rotation_column_major=[1., 0., 0., 0., 1., 0., 0., 0., 1.], translation_m=[0., 0., 0.]),
        rectification=dict(enabled=True, rgb_valid_mask_sha256=digest(domain.tobytes()),
            rgb_valid_mask_zlib_base64=base64.b64encode(zlib.compress(np.packbits(domain.ravel()).tobytes())).decode()),
        mode_depth_preset=dict(mode=mode, preset=preset, configured_unknown_preset=preset,
                              depth_scale_m_per_unit=unit, baseline_sha256='SIMULATED_not_a_device_baseline'))
    metadata = dict(schema=upstream.SCHEMA, synthetic_fixture=True, capture_id=capture_id,
        source_stamp_ns=source_stamp, geometry_activation_stamp_ns=identity['activation'],
        profile=profile, depth_scale_m_per_unit=unit, depth_scale_source='sdk_depth_sensor',
        device_frames=raw_frames, pair_timing={'accepted': True}, upstream_history_dependency=False,
        timestamp_meaning='SIMULATED host-read completion, not exposure time',
        regional_stationary_evidence_for_processed_comparison_only=dict(active=mode == 'unknown',
            alpha=.4, delta_depth_units=100, persistence=0, reason='SIMULATED_gate_evidence_not_a_filter_run'))
    metadata['planes'] = {n: dict(width=arrays[n].shape[1], height=arrays[n].shape[0],
        frame_id=upstream.PLANES[n][1], encoding=upstream.PLANES[n][0], dtype=arrays[n].dtype.str,
        data_sha256=digest(arrays[n].tobytes())) for n in upstream.PLANES}
    metadata['processed_comparison_hashes'] = {n: digest(arrays[n].tobytes()) for n in ('rgb', 'depth_processed')}
    envelope = dict(source_kind='synthetic_fixture', arrays=arrays, upstream_metadata=metadata,
                    source_provenance={'kind': 'SIMULATED_fixture', 'physical_accuracy_verified': False})
    if with_evidence:
        envelope['owner_evidence'] = owner_evidence(metadata, 'synthetic_fixture',
            owner_id='SIMULATED_owner', epoch=3, reset_reason='SIMULATED_explicit_history_start',
            initial_history_state='SIMULATED_empty', configuration={'mode': mode, 'preset': preset},
            advanced_json_text=' {"parameters": {"depthunits": "SIMULATED"}, "fixture": true}\n',
            advanced_readback_monotonic_sec=10. + index)
    return envelope


def messages(envelope):
    meta, arrays = envelope['upstream_metadata'], envelope['arrays']
    return {n: image_message(arrays[n], *(upstream.PLANES[n] if n in upstream.PLANES else
             ('bgr8' if n == 'rgb' else '16UC1', 'camera_link')), meta['source_stamp_ns']) for n in PLANES}


def ros_bytes(message):
    def string(raw):
        b = raw.encode(); return struct.pack('<I', len(b)) + b
    ns = message.header.stamp.to_nsec()
    return (struct.pack('<III', message.header.seq, ns//10**9, ns % 10**9) + string(message.header.frame_id) +
        struct.pack('<II', message.height, message.width) + string(message.encoding) +
        struct.pack('<BI', message.is_bigendian, message.step) + struct.pack('<I', len(message.data)) + bytes(message.data))


def save_fixture(folder, envelope):
    p = Path(folder); p.mkdir()
    writer = legacy.Writer(p)
    for n, message in messages(envelope).items():
        writer.write(n + '.rosmsg', ros_bytes(message))
        upstream.save_array(writer, n + '.npy', envelope['arrays'][n])
    writer.write('upstream_metadata.json', legacy.json_bytes(envelope['upstream_metadata']))
    writer.write('metadata.json', legacy.json_bytes(dict(source_kind='synthetic_fixture',
        rgb={'frame_id': 'camera_link'}, depth_processed={'frame_id': 'camera_link'})))
    writer.write('manifest.json', legacy.json_bytes({'files': writer.files.copy()}))
    return p
