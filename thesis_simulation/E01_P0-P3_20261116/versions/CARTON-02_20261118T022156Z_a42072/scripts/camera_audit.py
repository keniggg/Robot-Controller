#!/usr/bin/env python3
"""Offline audit of the 30 historical CARTON-01 RGB-D frames and archived TF."""
import argparse
import base64
import csv
import hashlib
import importlib.util
import json
from pathlib import Path
import struct
import zlib

import cv2
import numpy as np
import yaml


SDK_SO = Path('/home/zhuyupei/alicia_wa_full/.worktrees/protocol-v3-upgrade/.runtime/realsense-2.56.5/pyrealsense2.cpython-38-x86_64-linux-gnu.so')
SDK_WIKI = 'https://github.com/realsenseai/librealsense/wiki/Projection-in-RealSense-SDK-2.0'
SDK_ALIGN = 'https://github.com/realsenseai/librealsense/blob/v2.56.5/src/proc/align.cpp'
# ROS camera_link is x-forward, y-left, z-up.
T_LINK_FROM_OPTICAL = np.array([[0., 0., 1., 0.], [-1., 0., 0., 0.],
                                [0., -1., 0., 0.], [0., 0., 0., 1.]])
BASE_TOOL_CHAIN = ['base_link', 'Link1', 'Link2', 'Link3', 'Link4', 'Link5', 'Link6', 'Grasp_base', 'tool0']
PLANES = ('color_native', 'depth_native', 'depth_aligned_unfiltered',
          'depth_rectified_unfiltered', 'rgb', 'depth_processed', 'rgb_observed',
          'valid_depth', 'valid_depth_native', 'valid_depth_rectified_unfiltered')


def load(path):
    return json.loads(path.read_text())


def write(path, obj):
    with path.open('x') as stream:
        json.dump(obj, stream, indent=2, ensure_ascii=False, allow_nan=False)
        stream.write('\n')


def sha_file(path):
    digest = hashlib.sha256()
    with path.open('rb') as stream:
        for block in iter(lambda: stream.read(1024 * 1024), b''):
            digest.update(block)
    return digest.hexdigest()


def sha_array(*arrays):
    digest = hashlib.sha256()
    for arr in arrays:
        digest.update(np.ascontiguousarray(arr).tobytes())
    return digest.hexdigest()


def checked(path, evidence, expected=None):
    sha = sha_file(path)
    if expected is not None and sha != expected:
        raise ValueError(f'hash mismatch: {path}')
    evidence[str(path)] = sha
    return path


def pinhole_k(intr):
    width, height = intr['width'], intr['height']
    fx, fy, cx, cy = (float(intr[k]) for k in ('fx', 'fy', 'cx', 'cy'))
    if not width > 0 or not height > 0 or not np.isfinite([fx, fy, cx, cy]).all() or min(fx, fy) <= 0:
        raise ValueError('invalid intrinsic parameters')
    return np.array([[fx, 0., cx], [0., fy, cy], [0., 0., 1.]])


def pinhole_project(points, k):
    normalized = np.asarray(points) @ k.T
    return normalized[:, :2] / normalized[:, 2:3]


def pinhole_unproject(pixels, z, k):
    pixels = np.asarray(pixels)
    rays = np.column_stack((pixels, np.ones(len(pixels)))) @ np.linalg.inv(k).T
    return rays * np.asarray(z)[:, None]


def quaternion_matrix(q):
    x, y, z, w = np.asarray(q) / np.linalg.norm(q)
    return np.array([[1-2*(y*y+z*z),2*(x*y-z*w),2*(x*z+y*w)],
                     [2*(x*y+z*w),1-2*(x*x+z*z),2*(y*z-x*w)],
                     [2*(x*z-y*w),2*(y*z+x*w),1-2*(x*x+y*y)]])


def slerp(q0,q1,fraction):
    a = np.asarray(q0) / np.linalg.norm(q0)
    b = np.asarray(q1) / np.linalg.norm(q1)
    dot = float(a @ b)
    if dot < 0.:
        b, dot = -b, -dot
    if dot > 0.999999:
        return (1.-fraction)*a + fraction*b
    theta = np.arccos(np.clip(dot, -1., 1.))
    return (np.sin((1.-fraction)*theta)*a + np.sin(fraction*theta)*b) / np.sin(theta)


def rt_matrix(values):
    out = np.eye(4)
    out[:3, :3] = quaternion_matrix(values[3:])
    out[:3, 3] = values[:3]
    return out


def string_at(buffer, offset):
    length, = struct.unpack_from('<I', buffer, offset)
    start = offset + 4
    end = start + length
    if end > len(buffer):
        raise ValueError('incomplete serialized TF string')
    return buffer[start:end].decode(), end


def tf_at(buffer, offset):
    _, sec, nsec = struct.unpack_from('<III', buffer, offset)
    src, offset = string_at(buffer, offset + 12)
    child, offset = string_at(buffer, offset)
    values = struct.unpack_from('<7d', buffer, offset)
    return (src, child), (sec * 10**9 + nsec, values), offset + 56


def load_tf(folder, meta, evidence, manifest):
    static, dynamic = {}, {}
    authority = {}
    for item in meta['TF_authority_evidence']:
        name = item['serialized']
        buffer = checked(folder / name, evidence, manifest[name]['sha256']).read_bytes()
        is_static = item['topic'] == '/tf_static'
        count, offset = (1, 0) if is_static else (struct.unpack_from('<I', buffer)[0], 4)
        for _ in range(count):
            edge, tf, offset = tf_at(buffer, offset)
            authority[' -> '.join(edge)] = item['publisher_callerid']
            if is_static:
                static[edge] = tf[1]
            else:
                dynamic.setdefault(edge, []).append(tf)
        if offset != len(buffer):
            raise ValueError('serialized TF message length mismatch')
    return static, dynamic, authority


def compose_at(static, dynamic, stamp):
    composed = np.eye(4)
    bracket_deltas_ns = []
    for edge in zip(BASE_TOOL_CHAIN[:-1], BASE_TOOL_CHAIN[1:]):
        if edge in static:
            matrix = rt_matrix(static[edge])
        else:
            slots = sorted(dict(dynamic[edge]).items())
            stamps = np.array([x[0] for x in slots], dtype=np.int64)
            after = int(np.searchsorted(stamps, stamp))
            if after != len(stamps) and stamps[after] == stamp:
                matrix = rt_matrix(slots[after][1])
                bracket_deltas_ns.append([0, 0])
            elif after == 0 or after == len(stamps):
                raise ValueError(f'TF interpolation unavailable for {edge}')
            else:
                t0, v0 = slots[after - 1]
                t1, v1 = slots[after]
                fraction = (stamp - t0) / (t1 - t0)
                matrix = np.eye(4)
                matrix[:3, :3] = quaternion_matrix(slerp(v0[3:], v1[3:], fraction))
                matrix[:3, 3] = (1. - fraction) * np.asarray(v0[:3]) + fraction * np.asarray(v1[:3])
                bracket_deltas_ns.append([t0 - stamp, t1 - stamp])
        composed = composed @ matrix
    return composed, bracket_deltas_ns


def load_sdk(path):
    spec = importlib.util.spec_from_file_location('pyrealsense2', path)
    sdk = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(sdk)
    if sdk.__version__ != '2.56.5':
        raise ValueError('historical SDK numerical functions require 2.56.5')
    return sdk


def sdk_intr(sdk, cfg):
    intr = sdk.intrinsics()
    intr.width, intr.height = cfg['width'], cfg['height']
    intr.fx, intr.fy = cfg['fx'], cfg['fy']
    intr.ppx, intr.ppy = cfg['cx'], cfg['cy']
    intr.coeffs = cfg['coeffs']
    intr.model = getattr(sdk.distortion, cfg['model'])
    return intr


def exact_maps(sdk, profile):
    params = profile['rectification']
    raw, rect = params['source_intrinsics'], params['output_intrinsics']
    native_cv = sdk_intr(sdk, raw)
    ru, rv = np.meshgrid(np.arange(raw['width']), np.arange(raw['height']))
    source_rays = np.asarray([sdk.rs2_deproject_pixel_to_point(native_cv, (u, v), 1.) for u, v in zip(ru.ravel(), rv.ravel())])
    continuous = pinhole_project(source_rays, pinhole_k(rect))
    nearest = np.rint(continuous).astype(np.int64)
    if np.any(nearest < 0) or np.any(nearest[:,0] >= rect['width']) or np.any(nearest[:,1] >= rect['height']):
        raise ValueError('forward map leaves rectified canvas')
    target_indices = np.ravel_multi_index((nearest[:, 1], nearest[:, 0]), (rect['height'], rect['width']))
    source_indices = np.arange(ru.size, dtype=np.int64)
    nu, nv = np.meshgrid(np.arange(rect['width']), np.arange(rect['height']))
    # The archived inverse map computes the normalized coordinates in this order.
    destination_rays = np.c_[(nu.ravel() - rect['cx']) / rect['fx'],
                              (nv.ravel() - rect['cy']) / rect['fy'], np.ones(nu.size)]
    pull = np.asarray([sdk.rs2_project_point_to_pixel(native_cv, ray) for ray in destination_rays])
    map_x, map_y = pull[:, 0].reshape(nu.shape).astype(np.float32), pull[:, 1].reshape(nv.shape).astype(np.float32)
    rgb_support = (map_x >= 0) & (map_y >= 0) & (map_x <= raw['width'] - 1) & (map_y <= raw['height'] - 1)
    depth_support = np.zeros(nu.shape, dtype=bool)
    depth_support.ravel()[target_indices] = True
    if depth_support.sum() != ru.size or sha_array(source_indices, target_indices) != params['depth_forward_map_sha256']:
        raise ValueError('exact SDK forward map digest mismatch')
    if sha_array(map_x, map_y) != params['rgb_inverse_map_sha256']:
        raise ValueError('exact SDK RGB inverse map digest mismatch')
    advertised_rgb = np.unpackbits(np.frombuffer(zlib.decompress(base64.b64decode(params['rgb_valid_mask_zlib_base64'])), dtype='uint8'))
    if sha_array(rgb_support) != params['rgb_valid_mask_sha256'] or not np.array_equal(advertised_rgb[:rgb_support.size].reshape(rgb_support.shape), rgb_support):
        raise ValueError('RGB support digest or bitmap mismatch')
    return dict(source_indices=source_indices, target_indices=target_indices,
                depth_support_mask=depth_support, rgb_support_mask=rgb_support,
                inverse_rgb_x=map_x, inverse_rgb_y=map_y,
                quantization_max_xy_px=np.max(np.abs(continuous - nearest), axis=0).tolist())


def sdk_geometry(profile):
    return {key: profile[key] for key in ('device', 'native_depth_intrinsics', 'color_intrinsics',
            'geometry_intrinsics', 'depth_to_color_extrinsics', 'depth_scale_m_per_unit', 'alignment', 'sdk_version')}


def tests(maps, profile, audit_rows, chain_rows):
    k = pinhole_k(dict(width=640,height=480,fx=400,fy=500,cx=323,cy=240))
    xyz = np.array([[0., 0., .5], [0.01, -.02, .23], [-.035, .12, 1.23]])
    uv = pinhole_project(xyz,k)
    t_b_a = rt_matrix((.1,-.05,.02,0.,0.,np.sqrt(.5),np.sqrt(.5)))
    known = np.array([.1, .95, .02, 1.])
    position = np.array([1.,0.,0.,1.])
    enum = {
        'synthetic_pinhole_projection_unprojection': np.allclose(pinhole_unproject(uv,xyz[:,2],k), xyz, rtol=0., atol=1e-12),
        'synthetic_depth_units': np.isclose(2000 * .0001, .2, rtol=0., atol=1e-12),
        'synthetic_transform_direction': np.allclose(t_b_a @ position,known) and np.allclose(np.linalg.inv(t_b_a) @ known, position),
        'synthetic_optical_axes': np.array_equal(T_LINK_FROM_OPTICAL @ [0.,0.,1.,1.], [1.,0.,0.,1.]),
        'synthetic_intrinsics_reader': np.array_equal(k,[[400,0,323],[0,500,240],[0,0,1]]),
        'archived_exact_forward_map_640x480_to_653x489': sha_array(maps['source_indices'],maps['target_indices']) == profile['rectification']['depth_forward_map_sha256'],
        'archived_source_support_partition': int(maps['depth_support_mask'].sum()) == 307200 and int((~maps['depth_support_mask']).sum()) == 12117,
        'archived_all_30_pixel_value_replay': len(audit_rows) == 30 and all(r['rectified_depth_mismatched_cells'] == 0 for r in audit_rows),
        'archived_tf_direction_and_chain_replay': len(chain_rows) == 30 and max(x['chain_transform_max_abs_delta'] for x in chain_rows) < 1e-8,
    }
    return {key: bool(value) for key,value in enum.items()}


def summarize(value):
    data = np.asarray(value)
    return dict(min=float(data.min()), median=float(np.median(data)), max=float(data.max()))


def angle_deg(matrix):
    rot = matrix[:3,:3]
    sin = np.linalg.norm([rot[2,1]-rot[1,2],rot[0,2]-rot[2,0],rot[1,0]-rot[0,1]])/2
    cos = (np.trace(rot)-1)/2
    return float(np.degrees(np.arctan2(sin,cos)))


def csv_safe(record):
    return {k: json.dumps(v, ensure_ascii=False, separators=(',',':')) if isinstance(v,(list,dict)) else v for k,v in record.items()}


def make_record(frame, folder, evidence):
    manifest_path = checked(folder/'manifest.json', evidence)
    manifest = load(manifest_path)['files']
    for n in ('metadata.json', 'upstream_metadata.json'):
        checked(folder/n, evidence, frame['origin'][n]['sha256'])
    meta = load(folder/'metadata.json')
    upstream = load(folder/'upstream_metadata.json')
    paths = {}
    arrays = {}
    for name in PLANES:
        filename = name+'.npy'
        paths[name] = checked(folder/filename, evidence, manifest[filename]['sha256'])
        arrays[name] = np.load(paths[name], allow_pickle=False)
        plane = upstream['planes'].get(name)
        if plane is not None and (arrays[name].shape[:2] != (plane['height'],plane['width']) or sha_array(arrays[name]) != plane['data_sha256']):
            raise ValueError(f'archived plane payload mismatch {paths[name]}')
    for n in ('rgb.png', 'depth_rectified_unfiltered.npy', 'metadata.json', 'upstream_metadata.json'):
        checked(folder/n,evidence,frame['origin'][n]['sha256'])
    return manifest, meta, upstream, arrays


def run(root, prior, sdk_path):
    # All generated artifacts go only into the new version passed by the caller.
    output = root/'results/camera'
    output.mkdir(parents=True, exist_ok=True)
    mask_dir = output/'frame_masks'
    mask_dir.mkdir(exist_ok=False)
    report = root/'reports/CARTON-02_相机与坐标系审计.md'
    report.parent.mkdir(exist_ok=True)
    cv2.setNumThreads(1)
    evidence = {}
    index_path = checked(prior/'datasets/carton_real/index.json', evidence)
    frames = load(index_path)
    ordered_views = ['A','repeat','B']
    frames = sorted(frames,key=lambda x:(ordered_views.index(x['burst'].split('_')[0]),int(x['frame_id'])))
    first = Path(frames[0]['origin']['metadata.json']['source_path']).parent
    scene = first.parents[2]
    parent = prior.parent.parent
    historical_bank = checked(parent/'camera_history/quality_analysis/history_masks/rectification_support.npz',evidence)
    diag = load(checked(scene/'provenance/d405_carton_depth_baseline.json',evidence))
    name = diag['advanced_settings']['device']['name']
    base_profile = load(checked(first/'upstream_metadata.json',evidence,frames[0]['origin']['upstream_metadata.json']['sha256']))['profile']
    if diag['serial_number'] != base_profile['device']['serial_number']:
        raise ValueError('camera identity not bound')
    historical_sdk = checked(sdk_path.resolve(strict=True), evidence)
    sdk = load_sdk(historical_sdk)
    maps = exact_maps(sdk,base_profile)
    support, rgb_support = maps['depth_support_mask'], maps['rgb_support_mask']
    with np.load(historical_bank,allow_pickle=False) as earlier:
        if not all(np.array_equal(earlier[k],maps[k]) for k in earlier.files):
            raise ValueError('archived support map disagrees with SDK numeric replay')
    with (output/'rectification_support.npz').open('xb') as stream:
        np.savez_compressed(stream, **maps)
    specs = base_profile['rectification']
    raw_depth_info = base_profile['native_depth_intrinsics']
    color_info = base_profile['color_intrinsics']
    rect_info = base_profile['geometry_intrinsics']
    k_rect = pinhole_k(rect_info)
    ext_metadata = base_profile['depth_to_color_extrinsics']
    t_c_d = np.eye(4)
    t_c_d[:3,:3] = np.asarray(ext_metadata['rotation_column_major']).reshape((3,3),order='F')
    t_c_d[:3,3] = ext_metadata['translation_m']
    source_scale = float(base_profile['depth_scale_m_per_unit'])
    camera_rows, chain_rows, domain_rows = [], [], []
    # For this recording, coefficients are zero in the depth optical model.
    if any(raw_depth_info['coeffs']):
        raise ValueError('native diagnostic requires zero native depth distortion')
    dx,dy = np.meshgrid(np.arange(raw_depth_info['width']),np.arange(raw_depth_info['height']))
    depth_rays = np.stack(((dx-raw_depth_info['cx'])/raw_depth_info['fx'],
                           (dy-raw_depth_info['cy'])/raw_depth_info['fy'], np.ones(dx.shape)),axis=-1)
    z_multiplier = depth_rays @ (t_c_d[2,:3]-np.array([0,0,1.]))
    previous_capture_ids = set()
    for frame in frames:
        folder = Path(frame['origin']['metadata.json']['source_path']).parent
        manifest, meta, upstream, arr = make_record(frame, folder, evidence)
        profile = upstream['profile']
        if sdk_geometry(profile)!=sdk_geometry(base_profile) or profile['rectification']['digest']!=specs['digest']:
            raise ValueError('unexpected change of camera profile across bursts')
        if upstream['capture_id'] in previous_capture_ids:
            raise ValueError('duplicate archived capture id')
        previous_capture_ids.add(upstream['capture_id'])
        if not np.array_equal(k_rect,np.asarray(meta['geometry']['K'])):
            raise ValueError('saved rectified K inconsistent with SDK geometry')
        if meta['geometry']['intrinsics'] != rect_info:
            raise ValueError('rectified camera profile inconsistent with saved metadata')
        if not meta['geometry']['alignment_confirmed_from_runtime_profile'] or not profile['alignment']['enabled'] or profile['alignment']['target_stream'] != 'color':
            raise ValueError('SDK bound color alignment unavailable')
        if not np.allclose(t_c_d,np.asarray(meta['upstream']['T_color_optical_from_native_depth_optical']), atol=1.e-13, rtol=0.):
            raise ValueError('column-major SDK extrinsic mismatch')
        if upstream['source_stamp_ns'] != meta['rgb']['stamp_ns'] or upstream['source_stamp_ns'] != meta['depth_processed']['stamp_ns']:
            raise ValueError('capture is not the archived SDK/ROS same-read pair')
        valid_native = arr['depth_native'] > 0
        valid_aligned = arr['depth_aligned_unfiltered'] > 0
        valid_rectified = (arr['depth_rectified_unfiltered'] > 0) & support
        valid_processed = (arr['depth_processed'] > 0) & support
        for n, expected in [('valid_depth_native',valid_native),('valid_depth_rectified_unfiltered',valid_rectified),('valid_depth',valid_processed),('rgb_observed',rgb_support)]:
            if not np.array_equal(arr[n],expected):
                raise ValueError(f'archived validity/observability disagreement {folder/n}')
        rect_replay = np.zeros(support.shape,dtype=np.uint16)
        rect_replay.ravel()[maps['target_indices']] = arr['depth_aligned_unfiltered'].ravel()[maps['source_indices']]
        depth_diff = int(np.count_nonzero(rect_replay != arr['depth_rectified_unfiltered']))
        rgb_replay = cv2.remap(arr['color_native'],maps['inverse_rgb_x'],maps['inverse_rgb_y'],cv2.INTER_LINEAR)
        rgb_replay[~rgb_support] = 0
        rgb_diff = np.abs(rgb_replay.astype(np.int16)-arr['rgb'].astype(np.int16))
        # Native-to-aligned transfer should use unscaled input codes. Set membership alone
        # supports provenance and does not prove pixel-level alignment through the SDK.
        code_seen = np.zeros(65536,dtype=bool)
        code_seen[np.unique(arr['depth_native'])] = True
        aligned_code_absent = int(np.count_nonzero(valid_aligned & ~code_seen[arr['depth_aligned_unfiltered']]))
        z = arr['depth_native'] * source_scale
        near = valid_native & (z <= .30)
        delta_z_mm = (z*z_multiplier + t_c_d[2,3])*1000
        source_stamp = int(meta['geometry_reference_stamp_ns'])
        if source_stamp <= int(meta['geometry']['geometry_activation_stamp_ns']):
            raise ValueError('frame predates recorded camera activation')
        static, dynamic, authors = load_tf(folder,meta,evidence,manifest)
        calib_file = folder.parents[1]/'handeye_calibration.yaml'
        checked(calib_file,evidence,meta['calibration']['sha256'])
        cal = yaml.safe_load(calib_file.read_text())
        tf_cfg = cal['transformation']
        tool_cam_values = tuple(tf_cfg[key] for key in ('x','y','z','qx','qy','qz','qw'))
        if not np.allclose(static[('tool0','camera_link')],tool_cam_values,atol=1.e-12,rtol=0.):
            raise ValueError('retained hand-eye candidate disagrees with recorded TF authority')
        t_base_tool, brackets = compose_at(static,dynamic,source_stamp)
        t_tool_camera_link = rt_matrix(tool_cam_values)
        t_base_link = t_base_tool@t_tool_camera_link
        t_base_optical = t_base_link@T_LINK_FROM_OPTICAL
        t_meta_optical = np.asarray(meta['T_base_from_color_optical']['depth']['T_base_from_optical'])
        t_meta_link = np.asarray(meta['T_base_from_ROS_header']['depth']['T_target_from_source'])
        t_meta_depth = np.asarray(meta['upstream']['T_base_from_native_depth_optical'])
        max_tf_error = float(max(np.max(abs(t_base_optical-t_meta_optical)),
                                 np.max(abs(t_base_link-t_meta_link)),np.max(abs(t_base_optical@t_c_d-t_meta_depth))))
        if max_tf_error > 1.e-8 or not np.allclose(t_meta_optical,meta['T_base_from_color_optical']['rgb']['T_base_from_optical'], atol=1.e-8,rtol=0.):
            raise ValueError('recorded image-time coordinate chain inconsistency')
        stream = upstream['device_frames']
        sample_id = frame['sample_id']
        mask_path = mask_dir/(sample_id+'.npz')
        with mask_path.open('xb') as stream_out:
            np.savez_compressed(stream_out, native_valid=valid_native,
                aligned_valid=valid_aligned, aligned_missing=~valid_aligned,
                rectified_valid=valid_rectified, rectified_supported_missing=support & ~valid_rectified,
                rectified_structural_blank=~support, processed_valid=valid_processed,
                processed_supported_missing=support & ~valid_processed, processed_outside_support_positive=(arr['depth_processed']>0)&~support,
                rectified_support=support, rgb_support=rgb_support)
        domain_rows.append(dict(sample_id=sample_id,burst=frame['burst'],frame_id=frame['frame_id'],
            source_folder=str(folder), masks_path=str(mask_path.relative_to(root)), masks_sha256=sha_file(mask_path),
            native_positive=int(valid_native.sum()), aligned_positive=int(valid_aligned.sum()),
            rectified_supported_positive=int(valid_rectified.sum()), rectified_supported_missing=int((support & ~valid_rectified).sum()),
            rectified_structural_blank=int((~support).sum()), processed_supported_positive=int(valid_processed.sum()),
            processed_supported_missing=int((support & ~valid_processed).sum()),
            processed_outside_support_positive=int(((arr['depth_processed']>0)&~support).sum()),
            processed_new_positive_inside_support=int((valid_processed & ~valid_rectified).sum()),
            rectified_depth_mismatched_cells=depth_diff, rgb_replay_mismatched_cells=int(np.any(rgb_diff,axis=2).sum()),
            rgb_replay_max_abs_channel_difference=int(rgb_diff.max()), aligned_positive_codes_absent_from_native=aligned_code_absent,
            native_raw_to_color_abs_axial_depth_mm_near_0_to_300=summarize(np.abs(delta_z_mm[near])),
            native_raw_to_color_abs_axial_depth_mm_all=summarize(np.abs(delta_z_mm[valid_native])),
            filtered_validity_not_sensor_accuracy=True,
            rectified_depth_source=str(folder/'depth_rectified_unfiltered.npy'),
            processed_depth_source=str(folder/'depth_processed.npy')))
        camera_rows.append(dict(sample_id=sample_id,burst=frame['burst'],frame_id=frame['frame_id'],
            camera_model=name,serial_number=profile['device']['serial_number'],sdk_version=profile['sdk_version'],
            firmware_version=profile['device']['firmware_version'], depth_scale_m_per_count=source_scale,
            geometry_stamp_ns=source_stamp, rgb_stamp_ns=meta['rgb']['stamp_ns'],depth_stamp_ns=meta['depth_processed']['stamp_ns'],
            color_device_frame_number=stream['color']['frame_number'], depth_device_frame_number=stream['depth']['frame_number'],
            color_device_ms=stream['color']['device_timestamp_ms'],depth_device_ms=stream['depth']['device_timestamp_ms'],
            color_timestamp_domain=stream['color']['timestamp_domain'], depth_timestamp_domain=stream['depth']['timestamp_domain'],
            device_pair_skew_ms=upstream['pair_timing']['skew_ms'],stream_fps=upstream['pair_timing']['stream_fps'],
            depth_to_color_R_col_major=ext_metadata['rotation_column_major'],depth_to_color_translation_m=ext_metadata['translation_m'],
            native_rgb_intrinsics=color_info,native_depth_intrinsics=raw_depth_info, aligned_intrinsics=color_info,
            rectified_intrinsics=rect_info,processed_intrinsics=rect_info,
            native_rgb_shape=list(arr['color_native'].shape),native_depth_shape=list(arr['depth_native'].shape),
            aligned_depth_shape=list(arr['depth_aligned_unfiltered'].shape),rectified_depth_shape=list(arr['depth_rectified_unfiltered'].shape),
            processed_depth_shape=list(arr['depth_processed'].shape),encoding_native='Z16/uint16',
            sdk_color_alignment=profile['alignment']['enabled'],device_pair_accepted=upstream['pair_timing']['accepted'],
            rectification_digest=specs['digest'],sequence_dynamic=False,
            calibration_status=meta['calibration']['validation_status'],calibration_sha256=meta['calibration']['sha256'],
            registration_verified=meta['registration_verified'],history_timestamp_meaning=upstream['timestamp_meaning'],
            ros_source_skew_ns=meta['synchronization']['source_skew_ns'],
            joint_signed_offset_ns=meta['joint_feedback']['signed_offset_from_depth_ns'],
            joint_measured=meta['joint_feedback']['actual_feedback_source_confirmed'],
            joint_position_values=meta['joint_feedback']['values']['position'],
            capture_config_depth_filters=profile['depth_filters'],
            capture_config_preset=profile['mode_depth_preset'],
            metadata_path=str(folder/'metadata.json'),upstream_path=str(folder/'upstream_metadata.json')))
        chain_rows.append(dict(sample_id=sample_id,burst=frame['burst'],frame_id=frame['frame_id'],image_stamp_ns=source_stamp,
            T_base_from_tool0=t_base_tool.tolist(), T_tool0_from_camera_link=t_tool_camera_link.tolist(),
            T_base_from_color_optical=t_base_optical.tolist(), T_base_from_native_depth_optical=(t_base_optical@t_c_d).tolist(),
            source_tf_brackets_offsets_ns=brackets,source_tf_authorities=authors,chain_transform_max_abs_delta=max_tf_error,
            source_T_base_from_color_optical_diagnostic=t_meta_optical.tolist(),
            transform_scope='replay of recorded URDF/joints/handeye, no independent metric ground truth',
            calibration_path=str(calib_file),calibration_hash=meta['calibration']['sha256'],independent_handeye_verified=False))
    frame_times = {}
    first_tf = {}
    for tag in ordered_views:
        part = [r for r in camera_rows if r['burst'].split('_')[0]==tag]
        if len(part) != 10:
            raise ValueError('expected 10 frames per burst')
        stamps = np.array([r['geometry_stamp_ns'] for r in part],dtype=np.int64)
        if not np.all(np.diff(stamps)>0):
            raise ValueError('non-monotonic within-burst ROS stamps')
        frame_times[tag] = dict(n=10,first_ns=int(stamps[0]),last_ns=int(stamps[-1]),
            span_s=float((stamps[-1]-stamps[0])*1e-9),adjacent_dt_s=summarize(np.diff(stamps)*1e-9),
            device_pair_skew_ms=summarize([r['device_pair_skew_ms'] for r in part]),
            maximum_joint_range_within_burst=float(np.max(np.ptp([r['joint_position_values'] for r in part],axis=0))))
        first_tf[tag] = np.asarray(next(r['T_base_from_color_optical'] for r in chain_rows if r['burst'].split('_')[0]==tag))
    T_repeat_A = np.linalg.inv(first_tf['repeat'])@first_tf['A']
    T_B_A = np.linalg.inv(first_tf['B'])@first_tf['A']
    relative = dict(T_repeat_from_A=T_repeat_A.tolist(),T_B_from_A=T_B_A.tolist(),
        repeat_from_A_translation_norm_m=float(np.linalg.norm(T_repeat_A[:3,3])),
        repeat_from_A_rotation_angle_deg=angle_deg(T_repeat_A),
        B_from_A_translation_norm_m=float(np.linalg.norm(T_B_A[:3,3])),
        B_from_A_rotation_angle_deg=angle_deg(T_B_A))
    chain = dict(pixel_convention='u right, v down; pixel center (0,0) at top-left; metres for xyz; homogeneous column vectors',
        optical_axes='x camera-right, y camera-down, z camera-forward', ros_camera_link_axes='x forward, y left, z up',
        T_camera_link_from_color_optical=T_LINK_FROM_OPTICAL.tolist(),
        T_color_optical_from_native_depth_optical=t_c_d.tolist(),sdk_extrinsic_R_order='column-major',
        base_to_tool0_tf_tree=BASE_TOOL_CHAIN,T_camera_optical_from_mujoco_camera_axes=np.diag([1,-1,-1,1]).tolist(),
        composition=['T_base_from_color_optical = T_base_from_tool0 @ T_tool0_from_camera_link @ T_camera_link_from_color_optical',
                     'T_B_from_A = inverse(T_base_from_B) @ T_base_from_A',
                     'point_color = T_color_from_native_depth @ point_native_depth',
                     'rectified pixel to ray = inv(K_rect) @ [u, v, 1]; multiply by approximate aligned axial depth (metres)',
                     'forward rectification does not change optical axes or uint16 depth counts'],
        relative_first_frames=relative,per_frame=chain_rows,burst_timing=frame_times,
        temporal_scope='three independent bursts; host read completion not independently exposure calibrated',
        independent_handeye_verified=False,independent_registration_verified=False)
    audit = dict(canvas_depth_support_pixels=int(support.sum()),structural_blank_pixels=int((~support).sum()),
        rectified_rgb_support_pixels=int(rgb_support.sum()),rectified_rgb_padding_pixels=int((~rgb_support).sum()),
        mapping_contract={key: specs[key] for key in specs if key!='rgb_valid_mask_zlib_base64'},
        mapping_quantization_max_xy_px=maps['quantization_max_xy_px'],
        domain_notes={
            'native': '640x480 SDK native Z16 before host processing, in native depth optical axes; color separately recorded',
            'aligned': 'SDK align(color) -> 640x480 distorted color pixel domain; inherited Z16 count can be axial native-depth value',
            'rectified': '653x489 rectified pinhole in color optical axes; aligned values copied via exact injective nearest cell, no fill',
            'processed': 'separate saved 653x489 output after host processing, identical K/support contract, not used as raw',
            'native_and_aligned_validity':'positivity only; aligned zero may originate from missing input, disocclusion or mapping, sensor mechanism unresolved',
            'rectified_structural_blank':'grid cell has no preimage in the aligned lattice, never counted as in-support depth missing',
            'rgb_support':'sensor-observed rectified sample footprint, neither target visibility nor depth support'},
        native_depth_versus_color_axial_scope='derived with SDK factory transform under 0-300 mm source axial depths; different from alignment footprint/registration accuracy',
        rectification_support_path=str((output/'rectification_support.npz').relative_to(root)),
        archived_support_path=str(historical_bank),archived_support_sha256=evidence[str(historical_bank)],
        software_versions={'librealsense':sdk.__version__,'opencv':cv2.__version__,'numpy':np.__version__},
        check_summary={
            'frames':len(domain_rows),
            'exact_depth_replay_frames':sum(r['rectified_depth_mismatched_cells']==0 for r in domain_rows),
            'exact_rgb_replay_frames':sum(r['rgb_replay_mismatched_cells']==0 for r in domain_rows),
            'max_rgb_mismatched_cells':max(r['rgb_replay_mismatched_cells'] for r in domain_rows),
            'max_rgb_replay_abs_channel_difference':max(r['rgb_replay_max_abs_channel_difference'] for r in domain_rows),
            'max_aligned_positive_codes_absent_from_native':max(r['aligned_positive_codes_absent_from_native'] for r in domain_rows),
            'max_near_abs_native_to_color_axial_mm':max(r['native_raw_to_color_abs_axial_depth_mm_near_0_to_300']['max'] for r in domain_rows),
            'max_chain_transform_abs_delta':max(r['chain_transform_max_abs_delta'] for r in chain_rows)},
        frames=domain_rows)
    with (output/'camera_parameter_audit.csv').open('x',newline='') as stream_out:
        writer=csv.DictWriter(stream_out,fieldnames=list(camera_rows[0]))
        writer.writeheader()
        writer.writerows(csv_safe(row) for row in camera_rows)
    write(output/'transform_chain.json',chain)
    write(output/'image_domain_support_audit.json',audit)
    write(output/'source_hashes.json',evidence)
    suite = tests(maps,base_profile,domain_rows,chain_rows)
    write(output/'camera_unit_tests.json',dict(scope='synthetic software unit tests and archived conformance checks, not physical accuracy checks',
                                             results=suite, passed=sum(suite.values()),total=len(suite)))
    if not all(suite.values()):
        raise ValueError('camera audit software or snapshot conformance failed; preserve outputs as failures')
    write_report(report,audit,chain,camera_rows)
    print(json.dumps(audit['check_summary'],ensure_ascii=False))


def write_report(report,audit,chain,rows):
    brief=audit['check_summary']
    timing=chain['burst_timing']
    relative=chain['relative_first_frames']
    row=rows[0]
    k=row['rectified_intrinsics']
    color=row['native_rgb_intrinsics']
    native=row['native_depth_intrinsics']
    spans='、'.join(f'{view} {values["span_s"]:.6f} s' for view,values in timing.items())
    skips='、'.join(f'{view} {values["device_pair_skew_ms"]["min"]:.3f}–{values["device_pair_skew_ms"]["max"]:.3f} ms' for view,values in timing.items())
    errors=audit['mapping_quantization_max_xy_px']
    with report.open('x') as stream:
        stream.write(f"""# CARTON-02 相机与坐标系审计

30 帧来自同一台 {row['camera_model']}，序列号 {row['serial_number']}，固件 {row['firmware_version']}，采集 SDK {row['sdk_version']}。三个 burst 各 10 帧且相互独立，记录跨度为 {spans}。每段内七项记录关节位置的范围均为 0。设备 RGB-D 配对时差 {skips}。保存的 ROS 时间是主机读取结束时刻，设备配对与 TF 绑定均可复核，独立曝光时钟未经标定。

|域|画布|内参与物理含义|
|---|---|---|
|SDK 原生 RGB|640×480|fx={color['fx']:.4f}、fy={color['fy']:.4f}、cx={color['cx']:.4f}、cy={color['cy']:.4f} px，inverse Brown Conrady|
|SDK 原生深度|640×480|Z16，fx=fy={native['fx']:.4f}、cx={native['cx']:.4f}、cy={native['cy']:.4f} px，Brown Conrady 系数全零，深度光学系|
|Aligned 深度|640×480|SDK 向彩色流配准，沿用原 RGB 像素域。传递原生 Z16 计数，像素投影到彩色域后轴向深度仍有近似|
|Rectified 深度及 RGB|653×489|fx={k['fx']:.4f}、fy={k['fy']:.4f}、cx={k['cx']:.4f}、cy={k['cy']:.4f} px，零畸变的针孔模型|
|Processed|653×489|后处理与未滤波矫正层分开保存，沿用矫正域 K，处理状态见逐帧 metadata|

深度比例尺 {row['depth_scale_m_per_count']:.12f} m/count。使用绑定到历史采集的 SDK 数值函数重算源像素射线与最近中心落点，重算的正向映射、RGB 反向映射和 RGB 支持位图与记录 SHA256 一致。横纵舍入上限分别为 {errors[0]:.6f} 与 {errors[1]:.6f} px。Aligned→Rectified 深度整帧逐值一致 **{brief['exact_depth_replay_frames']}/30**，RGB 离线重建整帧逐值一致 **{brief['exact_rgb_replay_frames']}/30**，单个通道最大差 {brief['max_rgb_replay_abs_channel_difference']} count。各阶段结果与像素掩码见 results/camera。

矫正深度格总数 319317，其中 **307200** 个有 aligned 源格，**12117** 个为结构性空白。彩色支持域另一套位图共有 **{audit['rectified_rgb_support_pixels']}** 个格。支持范围内为零的深度另记为缺失，它可能已在 SDK 配准阶段产生。本次保留了原生、aligned、rectified 与 processed 各阶段的数值有效域。在本批近距原生有效点上，按记录 SDK 刚体变换估计，原生 Z 与同点彩色光学 Z 的差最大约 {brief['max_near_abs_native_to_color_axial_mm']:.3f} mm。该量只描述轴向参数化，RGB 与深度边缘的真实配准精度仍无独立标靶结果。

光学轴为 x 右、y 下、z 前，ROS camera_link 为 x 前、y 左、z 上。右乘列向量，矩阵以目标坐标系 from 源坐标系命名。用归档 tf_static 与图像时间两侧的 tf_dynamic 恢复 base_link→关节链→tool0，并乘记录的手眼与轴系矩阵。重算链路与元数据矩阵元素最大差 {brief['max_chain_transform_abs_delta']:.2e}。A 与 repeat 首帧相对位移约 {relative['repeat_from_A_translation_norm_m']*1000:.6f} mm、转角约 {relative['repeat_from_A_rotation_angle_deg']:.6f}°，A 到 B 约 {relative['B_from_A_translation_norm_m']*1000:.2f} mm、{relative['B_from_A_rotation_angle_deg']:.2f}°。A→B 的计算方向为 inverse(T_base_from_B) @ T_base_from_A。手眼 YAML 与归档 TF 同源，记录仍标记 not_independently_verified、registration_verified=false。链路自洽支持用这些矩阵复算，无法给出实测外参准确度或独立六自由度位姿。

本轮证据表明三组在软件上使用同一套 K 与畸变/矫正配置，未发现源像素到矫正格的漏转换。独立外参、实机 RGB-D 边缘配准与曝光时钟标定仍缺失。轴系与对齐传值规则见 [RealSense SDK 投影说明]({SDK_WIKI})、[librealsense 2.56.5 对齐源码]({SDK_ALIGN})。
""")


if __name__ == '__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--root',type=Path,required=True)
    parser.add_argument('--prior',type=Path,required=True)
    parser.add_argument('--sdk-module',type=Path,default=SDK_SO)
    args=parser.parse_args()
    run(args.root.resolve(strict=True),args.prior.resolve(strict=True),args.sdk_module)
