"""Lossless per-capture field adapter. No ROS, SDK, filtering or inference."""
import copy
import hashlib
import io
import json
import math
from pathlib import Path
import struct
from types import SimpleNamespace

import numpy as np
from frozen_helpers import geometry, legacy, upstream

PLANES = tuple(upstream.PLANES) + ('rgb', 'depth_processed')
SOURCE_KINDS = ('synthetic_fixture', 'legacy_saved', 'live_observer')
MAX_PAIR_BYTES = 16 * 1024**2


class ContractError(ValueError):
    pass


def digest(data):
    return hashlib.sha256(data).hexdigest()


def clone(value):
    return json.loads(json.dumps(value, allow_nan=False))


def unknown(reason):
    return dict(status='unknown', value=None, reason=reason)


def observed(value, provenance):
    return dict(status='recorded', value=clone(value), provenance=provenance)


def stamp(value):
    return SimpleNamespace(to_nsec=lambda: value, secs=value // 10**9, nsecs=value % 10**9)


def image_message(array, encoding, frame_id, stamp_ns, seq=0):
    a = np.asarray(array)
    if a.ndim not in (2, 3):
        raise ContractError('image dimensions invalid')
    payload = a.tobytes(order='C')
    return SimpleNamespace(data=payload, width=a.shape[1], height=a.shape[0],
        step=len(payload) // a.shape[0], encoding=encoding, is_bigendian=int(a.dtype.byteorder == '>'),
        header=SimpleNamespace(stamp=stamp(stamp_ns), frame_id=frame_id, seq=seq),
        _connection_header={'callerid': '/supervisor_camera'})


def decode_ros_image(data):
    """Parse saved sensor_msgs/Image wire bytes without importing ROS packages."""
    if len(data) > MAX_PAIR_BYTES:
        raise ContractError('saved ROS image exceeds bound')
    offset = 0

    def take(fmt):
        nonlocal offset
        n = struct.calcsize(fmt)
        if offset + n > len(data):
            raise ContractError('truncated ROS Image')
        value = struct.unpack_from(fmt, data, offset)
        offset += n
        return value

    def blob():
        nonlocal offset
        n = take('<I')[0]
        if offset + n > len(data):
            raise ContractError('truncated ROS Image blob')
        value = data[offset:offset+n]
        offset += n
        return value

    seq, secs, nsecs = take('<III')
    if nsecs >= 10**9:
        raise ContractError('ROS nanosecond field invalid')
    frame_id = blob().decode('utf-8')
    height, width = take('<II')
    encoding = blob().decode('utf-8')
    endian = take('<B')[0]
    step = take('<I')[0]
    payload = blob()
    if offset != len(data):
        raise ContractError('ROS Image has trailing bytes')
    msg = SimpleNamespace(data=payload, width=width, height=height, step=step,
        encoding=encoding, is_bigendian=endian,
        header=SimpleNamespace(stamp=stamp(secs*10**9+nsecs), frame_id=frame_id, seq=seq))
    legacy.image_array(msg)  # Existing row-stride/encoding/byte-order checks.
    return msg


def bind_evidence(metadata, evidence, source_kind):
    if evidence is None:
        return None
    if evidence.get('schema') != 'rgbd_owner_evidence_v1' or evidence.get('source_kind') != source_kind:
        raise ContractError('owner evidence schema or provenance differs')
    for key in ('capture_id', 'source_stamp_ns', 'geometry_activation_stamp_ns'):
        if evidence.get(key) != metadata.get(key):
            raise ContractError('owner evidence is not bound to capture: ' + key)
    expected_frames = {k: v['frame_number'] for k, v in metadata['device_frames'].items()}
    if evidence.get('device_frame_numbers') != expected_frames:
        raise ContractError('owner evidence SDK frame identity differs')
    owner, epoch = evidence.get('owner_id'), evidence.get('epoch')
    if owner is not None and (not isinstance(owner, str) or not owner):
        raise ContractError('owner_id invalid')
    if epoch is not None and (type(epoch) is not int or epoch < 0):
        raise ContractError('history epoch invalid')
    return clone(evidence)


def advanced_record(evidence):
    if not evidence or evidence.get('advanced_json_text') is None:
        return unknown('complete capture-bound SDK advanced readback absent'), None
    if not evidence.get('owner_id') or evidence.get('epoch') is None:
        raise ContractError('advanced readback lacks owner/epoch binding')
    text = evidence['advanced_json_text']
    when = evidence.get('advanced_readback_monotonic_sec')
    if (not isinstance(text, str) or len(text.encode()) > 1024**2 or
            isinstance(when, bool) or not isinstance(when, (float, int)) or not math.isfinite(when) or when < 0):
        raise ContractError('advanced readback text or timestamp invalid')

    def pairs(rows):
        result = {}
        for k, v in rows:
            if k in result:
                raise ContractError('duplicate advanced JSON key')
            result[k] = v
        return result

    def reject_constant(value):
        raise ContractError('non-finite advanced JSON constant: ' + value)

    try:
        obj = json.loads(text, object_pairs_hook=pairs, parse_constant=reject_constant)
    except (ValueError, TypeError) as exc:
        raise ContractError('invalid advanced JSON: ' + str(exc))
    if not isinstance(obj, dict) or not isinstance(obj.get('parameters'), dict):
        raise ContractError('advanced readback parameters absent')
    raw = text.encode('utf-8')
    semantic = json.dumps(obj, sort_keys=True, separators=(',', ':'), ensure_ascii=True, allow_nan=False).encode()
    return dict(status='recorded', raw_file='advanced_parameters.original.json', raw_sha256=digest(raw),
        semantic_sha256=digest(semantic), semantic_hash_convention='sorted compact ASCII JSON object',
        readback_monotonic_sec=when, owner_id=evidence['owner_id'], epoch=evidence['epoch'],
        scope='caller-supplied same-capture readback; no SDK request performed by this adapter'), raw


def prepare(envelope):
    """Freeze/validate all six planes, preserving actual condition and unknowns."""
    kind = envelope.get('source_kind')
    if kind not in SOURCE_KINDS:
        raise ContractError('explicit source_kind required')
    metadata = clone(envelope['upstream_metadata'])
    if metadata.get('synthetic_fixture') is True and kind != 'synthetic_fixture':
        raise ContractError('explicit simulated metadata cannot be promoted to saved real or live capture')
    if kind == 'synthetic_fixture' and metadata.get('synthetic_fixture') is not True:
        raise ContractError('simulated fixture must carry its explicit metadata marker')
    if set(envelope['arrays']) != set(PLANES):
        raise ContractError('six exact plane names required; processed is never a native substitute')
    arrays = {}
    byte_count = 0
    for name in PLANES:
        a = np.asarray(envelope['arrays'][name])
        expected = np.dtype('u1') if name in ('color_native', 'rgb') else np.dtype('<u2')
        dims = 3 if name in ('color_native', 'rgb') else 2
        if a.dtype != expected or a.ndim != dims or (dims == 3 and a.shape[2] != 3) or not a.size:
            raise ContractError('plane dtype/shape invalid: ' + name)
        byte_count += a.nbytes
        if byte_count > MAX_PAIR_BYTES:
            raise ContractError('pair memory budget exceeded')
        # Detached immutable bytes; never retain a mutable SDK/transport array.
        arrays[name] = np.frombuffer(a.tobytes(order='C'), dtype=a.dtype).reshape(a.shape)
    profile = metadata['profile']
    unit = metadata['depth_scale_m_per_unit']
    source_stamp = metadata['source_stamp_ns']
    if type(source_stamp) is not int or source_stamp <= 0:
        raise ContractError('source_stamp_ns invalid')
    images = {n: image_message(arrays[n], *upstream.PLANES[n], source_stamp) for n in upstream.PLANES}
    processed = {'rgb': image_message(arrays['rgb'], 'bgr8', 'camera_link', source_stamp),
                 'depth_processed': image_message(arrays['depth_processed'], '16UC1', 'camera_link', source_stamp)}
    try:
        upstream.validate(metadata, images, processed, metadata['geometry_activation_stamp_ns'], legacy.image_array, source_stamp)
    except (KeyError, TypeError, ValueError, AttributeError) as exc:
        raise ContractError('existing collector binding check: ' + str(exc))
    K = profile['geometry_intrinsics']
    for name in ('rgb', 'depth_processed'):
        if arrays[name].shape[:2] != (K['height'], K['width']):
            raise ContractError('processed plane does not match its geometry K: ' + name)
    evidence = bind_evidence(metadata, envelope.get('owner_evidence'), kind)
    advanced, raw_advanced = advanced_record(evidence)
    regional = metadata.get('regional_stationary_evidence_for_processed_comparison_only')
    owner_id = evidence.get('owner_id') if evidence else None
    epoch = evidence.get('epoch') if evidence else None
    reset = evidence.get('reset_reason') if evidence else None
    model_keys = {'color_native': 'color_intrinsics', 'depth_native': 'native_depth_intrinsics',
                  'depth_aligned_unfiltered': 'color_intrinsics', 'depth_rectified_unfiltered': 'geometry_intrinsics',
                  'rgb': 'geometry_intrinsics', 'depth_processed': 'geometry_intrinsics'}
    planes, masks = {}, {}
    for name, a in arrays.items():
        model = clone(profile[model_keys[name]])
        depth = a.ndim == 2
        valid = geometry.valid_depth(a) if depth else np.ones(a.shape[:2], bool)
        masks['valid_' + name] = valid
        domain = None
        if name in ('depth_rectified_unfiltered', 'rgb', 'depth_processed'):
            rect = profile.get('rectification', {})
            if rect.get('enabled') is False:
                domain = np.ones(a.shape[:2], bool)
            elif rect.get('rgb_valid_mask_zlib_base64') is not None:
                domain = geometry.rgb_observed_mask(rect, a.shape[:2])
        else:
            domain = np.ones(a.shape[:2], bool)
        if domain is not None:
            masks['domain_' + name] = domain
        planes[name] = dict(capture_id=metadata['capture_id'], array=name + '.npy', data_sha256=digest(a.tobytes(order='C')),
            dtype=a.dtype.str, shape=list(a.shape), encoding='16UC1' if depth else 'bgr8',
            header_frame_id=upstream.PLANES[name][1] if name in upstream.PLANES else 'camera_link',
            intrinsics_axes_frame='camera_depth_optical_frame' if name == 'depth_native' else 'camera_color_optical_frame',
            intrinsics=model, K=[[model['fx'], 0, model['cx']], [0, model['fy'], model['cy']], [0, 0, 1]],
            distortion=dict(model=model['model'], coeffs=model['coeffs']),
            depth_scale_m_per_unit=unit if depth else None,
            numerical_valid_mask='valid_' + name + '.npy',
            domain_mask=('domain_' + name + '.npy') if domain is not None else None,
            domain_status='recorded_grid' if domain is not None else 'unknown',
            domain_meaning='image-ray grid; numerical depth validity separate; no semantic or physical-accuracy truth',
            zero_count=int(np.count_nonzero(a == 0)) if depth else None,
            processing_stage='actual_processed_output' if name in ('rgb', 'depth_processed') else 'upstream_unfiltered_host_stage')
    record = dict(schema='rgbd_recording_frame_v1', capture_id=metadata['capture_id'], source_kind=kind,
        source_stamp_ns=source_stamp, geometry_activation_stamp_ns=metadata['geometry_activation_stamp_ns'],
        device_frames=metadata['device_frames'], pair_timing=metadata['pair_timing'],
        timestamp_meaning=metadata.get('timestamp_meaning', 'unknown; not exposure calibrated'),
        planes=planes, depth_to_color_extrinsics=profile.get('depth_to_color_extrinsics'),
        actual_profile=observed(profile, 'same-capture upstream metadata; source_kind defines synthetic/saved/live'),
        configured_values=(observed(envelope['configured_values'], 'configuration only; not effective SDK readback')
                           if envelope.get('configured_values') is not None else unknown('no configuration snapshot supplied')),
        owner_configuration=(observed(evidence['configuration'], 'capture-bound owner evidence')
                             if evidence and evidence.get('configuration') is not None else unknown('capture-bound configuration readback absent')),
        advanced_parameters=advanced,
        filter_state=dict(owner_id=observed(owner_id, 'capture-bound private owner token; not hardware accuracy evidence') if owner_id is not None else unknown('same-read owner token absent'),
            epoch=observed(epoch, 'capture-bound history epoch') if epoch is not None else unknown('same-read epoch absent'),
            reset_reason=observed(reset, 'capture-bound reset event') if reset is not None else unknown('reset reason not recorded; no cold-start claim'),
            qualification=observed(regional, 'exact upstream metadata read; legacy active bit not substituted') if regional is not None else unknown('same-read regional qualification absent'),
            initial_history_state=(observed(evidence['initial_history_state'], 'explicit owner evidence')
                if evidence and evidence.get('initial_history_state') is not None else unknown('initial SDK filter state absent'))),
        source_provenance=clone(envelope.get('source_provenance', {})),
        physical_accuracy_verified=False, exact_filter_replay_claimed=False, budget_assigns_independent_samples=False)
    if evidence:
        record['advanced_parameters_reference']=(observed(evidence['advanced_parameters_reference'],'actual boundary readback; not a fresh per-frame assertion')
            if evidence.get('advanced_parameters_reference') is not None else unknown('boundary readback reference absent'))
        record['source_phase_evidence']=(observed(evidence['phase_result'],'actual camera read stages, including failed stages')
            if evidence.get('phase_result') is not None else unknown('source phase trace absent'))
        record['context_sequences']=(observed(evidence['context_sequences'],'actual continuous stream references; no TF fitting')
            if evidence.get('context_sequences') is not None else unknown('continuous context references absent'))
    documents = dict(envelope.get('source_documents', {}))
    if raw_advanced is not None:
        documents['advanced_parameters.original.json'] = raw_advanced
    for name, value in documents.items():
        if name in ('.', '..') or Path(name).name != name or not isinstance(value, bytes):
            raise ContractError('source document must be a flat filename and bytes')
    return dict(record=record, arrays=arrays, masks=masks, source_documents=documents,
                upstream_metadata=metadata, pair_bytes=byte_count)


def from_saved(folder):
    """Read one finite legacy frame, verifying all original manifest bytes."""
    folder = Path(folder)
    if folder.is_symlink():
        raise ContractError('saved folder is a symlink')
    manifest_bytes = (folder / 'manifest.json').read_bytes()
    manifest = json.loads(manifest_bytes)
    for name, item in manifest['files'].items():
        p = folder / name
        if Path(name).is_absolute() or '..' in Path(name).parts or any(q.is_symlink() for q in [p] + list(p.parents) if q != folder.parent):
            raise ContractError('unsafe saved manifest path')
        b = p.read_bytes()
        if len(b) != item['bytes'] or digest(b) != item['sha256']:
            raise ContractError('saved source file hash differs: ' + name)
    if not (folder / 'upstream_metadata.json').is_file():
        raise ContractError('legacy processed-only record has no upstream; no substitution')
    mb = (folder / 'upstream_metadata.json').read_bytes()
    metadata = json.loads(mb)
    source_record_bytes = (folder / 'metadata.json').read_bytes()
    source_record = json.loads(source_record_bytes)
    arrays = {}
    for name in PLANES:
        msg = decode_ros_image((folder / (name + '.rosmsg')).read_bytes())
        if msg.header.stamp.to_nsec() != metadata['source_stamp_ns']:
            raise ContractError('saved ROS message stamp differs: ' + name)
        expected_encoding, expected_frame = (upstream.PLANES[name] if name in upstream.PLANES
            else ('bgr8' if name == 'rgb' else '16UC1', source_record[name]['frame_id']))
        if msg.encoding != expected_encoding or msg.header.frame_id != expected_frame:
            raise ContractError('saved ROS message frame or encoding differs: ' + name)
        a = legacy.image_array(msg)
        saved = np.load(str(folder / (name + '.npy')), allow_pickle=False, mmap_mode='r')
        if a.shape != saved.shape or a.dtype != saved.dtype or a.tobytes() != saved.tobytes():
            raise ContractError('saved NPY and original ROS message differ: ' + name)
        arrays[name] = a
    kind = 'synthetic_fixture' if metadata.get('synthetic_fixture') is True else 'legacy_saved'
    return dict(source_kind=kind, upstream_metadata=metadata, arrays=arrays,
        source_documents={'upstream_metadata.original.json': mb, 'metadata.original.json': source_record_bytes,
                          'source_manifest.original.json': manifest_bytes},
        source_provenance={'original_frame': str(folder), 'original_manifest_sha256': digest(manifest_bytes),
                           'interpretation': 'explicit simulated saved fixture' if kind == 'synthetic_fixture' else
                           'finite saved frame; original condition preserved; not live capture or temporal replay'})
