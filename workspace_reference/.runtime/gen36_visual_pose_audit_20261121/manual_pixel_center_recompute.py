#!/usr/bin/env python3
"""Recompute five sealed manual-board observations; no ROS/device initialization.

Run through tools/with_local_realsense_sdk.sh with the existing OpenCV 4.13
environment. Only AST-selected mathematical/detector definitions are executed
from the tracker. No calibration, intrinsics, IDs, or image selection is fitted.
"""
import argparse
import ast
from copy import deepcopy
import hashlib
import itertools
import json
import os
from pathlib import Path
import resource
import shutil
import sys
import time
from types import SimpleNamespace

import cv2
import numpy as np
import pyrealsense2 as sdk
import rosbag


WT = Path('/home/zhuyupei/alicia_wa_full/.worktrees/protocol-v3-upgrade')
MAINT = Path('/home/zhuyupei/ssd_data/实验记录/Robot-Controller/maintenance')
INPUTS = MAINT / 'gen36_handeye_refit_crosscheck_20261121_a01/inputs'
OUTPUT = MAINT / 'gen36_offline_resume_20261121_a02/manual_pixel_center_recompute.json'
TRACKER = WT / 'src/real-arm/alicia_d_calibration/scripts/charuco_tracker.py'
ARCHIVED = (MAINT / 'gen36_request680_table_and_planning_20261121_a04/A04_second_view'
            / 'board_observations/station3_20261121T100504297899Z/offline_quality')
CHECKER = ARCHIVED / 'compare.py'
OLD_COMPARISON = ARCHIVED / 'comparison.json'
EXTRACTOR = MAINT / 'gen36_coordinate_chain_audit_20261121_a01/inspect_station.py'
TRACKER_SHA = 'dda4b09d50f525c5ab769ac236b4eb63f10e43443cfa6d279922618da28817d4'
CHECKER_SHA = 'b3787f42c39275c04e6a62c27be40f78e6dbafbd11e8cd13d51d9d863796a94b'
EXTRACTOR_SHA = 'd5b19f0860d86016b857901a3ee73f6fec0f46387ac93f4cea3062e7f01c7446'


def require(condition, message):
    if not condition:
        raise ValueError(message)


def sha(path):
    result = hashlib.sha256()
    with Path(path).open('rb') as stream:
        for block in iter(lambda: stream.read(2**20), b''):
            result.update(block)
    return result.hexdigest()


def json_sha(value):
    return hashlib.sha256(json.dumps(value, sort_keys=True, allow_nan=False).encode()).hexdigest()


def angle(rotation):
    r = np.asarray(rotation)
    sine = np.linalg.norm([r[2, 1]-r[1, 2], r[0, 2]-r[2, 0], r[1, 0]-r[0, 1]]) / 2
    return float(np.degrees(np.arctan2(sine, (np.trace(r)-1)/2)))


def stats(values):
    values = np.asarray(values, dtype=float)
    require(values.size > 0 and np.isfinite(values).all(), 'invalid summary values')
    return dict(min=float(values.min()), p05=float(np.percentile(values, 5)),
                median=float(np.median(values)), p95=float(np.percentile(values, 95)),
                max=float(values.max()))


def load_pure_tracker():
    require(sha(TRACKER) == TRACKER_SHA, 'production tracker changed; provenance must be reviewed')
    tree = ast.parse(TRACKER.read_text())
    functions = {'prepare_detection_image', 'rescale_corners_to_source', 'marker_roi',
                 'runtime_color_model_evidence'}
    methods = {'_board_points', '_edge_clearance_px', '_detect_markers_in_roi', 'detect_charuco_board'}
    nodes = []
    lines = {}
    for node in tree.body:
        if isinstance(node, ast.FunctionDef) and node.name in functions:
            nodes.append(node)
            lines[node.name] = [node.lineno, node.end_lineno]
        elif isinstance(node, ast.ClassDef) and node.name == 'RuntimeColorModel':
            nodes.append(node)
            lines[node.name] = [node.lineno, node.end_lineno]
        elif isinstance(node, ast.ClassDef) and node.name == 'CharucoTracker':
            selected = [item for item in node.body if isinstance(item, ast.FunctionDef) and item.name in methods]
            require({item.name for item in selected} == methods, 'detector method missing')
            for item in selected:
                lines['CharucoTracker.'+item.name] = [item.lineno, item.end_lineno]
            node = deepcopy(node)
            node.body = selected
            nodes.append(node)
    require(len(nodes) == 6, 'pure tracker AST selection incomplete')

    def detector_failure(message):
        raise ValueError('offline detector exception: '+str(message))

    env = dict(np=np, cv2=cv2, aruco=cv2.aruco, deepcopy=deepcopy,
               hashlib=hashlib, json=json, rospy=SimpleNamespace(logwarn=detector_failure))
    # The package __init__ files are empty; rgbd_rectification contains pure
    # contract/math definitions. No tracker module top-level imports or main run.
    sys.path.insert(0, str(WT/'src/alicia_flexible_grasp_supervisor/src'))
    exec(compile(ast.Module(body=nodes, type_ignores=[]), str(TRACKER), 'exec'), env)
    probe = np.array([[[20., 10.], [40., 30.]]], dtype=np.float32)
    require(np.array_equal(env['rescale_corners_to_source'](probe, 1.5, (7, 9)),
                           probe/np.float32(1.5)+np.array([7, 9], dtype=np.float32)),
            'selected source is not the historical direct-division helper')
    return env, lines


def new_tracker(env, board, params):
    t = env['CharucoTracker'].__new__(env['CharucoTracker'])
    t.dictionary = cv2.aruco.getPredefinedDictionary(getattr(cv2.aruco, board['dictionary']))
    t.board = cv2.aruco.CharucoBoard(tuple(board['squares']), board['square_m'], board['marker_m'], t.dictionary)
    t.board.setLegacyPattern(board['legacy_pattern'])
    t.detection_scale = board['detection_scale']
    t.detection_roi_padding_px = board['detection_roi_padding_px']
    t.detection_roi = None
    evidence = env['runtime_color_model_evidence'](params, 'camera_link', '/supervisor/camera/color/image_raw')
    t.runtime_model = env['RuntimeColorModel'](evidence, sdk=sdk)
    require(t.runtime_model.rgb_valid is not None, 'original rectified RGB support unavailable')
    return t


def solve(model, obj, pixels):
    rvec, tvec, rms = model.solve(obj, pixels)
    pose = np.eye(4)
    pose[:3, :3], pose[:3, 3] = cv2.Rodrigues(rvec)[0], tvec.reshape(3)
    return pose, float(rms)


def process_station(index, env, checker_board, sources):
    path = INPUTS / ('station%d.json' % index)
    data = json.loads(path.read_text())
    sources[str(path)] = sha(path)
    require(data['camera_checker_sha256'] == CHECKER_SHA, 'station checker hash mismatch')
    require(data['board'] == checker_board, 'saved board/scale differs from archived checker')
    require(data['opencv'] == cv2.__version__, 'OpenCV version differs from original station')
    t = new_tracker(env, data['board'], data['camera_parameters'])
    require(t.runtime_model.fingerprint == data['geometry_fingerprint'], 'camera fingerprint mismatch')
    require(t.runtime_model.evidence['sdk_version'] == sdk.__version__, 'SDK version mismatch')
    rows = data['rows']
    require(all(a['source_stamp_ns'] < b['source_stamp_ns'] for a, b in zip(rows, rows[1:])), 'rows not ordered')
    # The original extractor calls estimate only after assigning T_base_optical.
    # Include rejected detections too, so the historical ROI cache order is kept.
    needed = {r['source_stamp_ns']: r for r in rows if 'T_base_optical' in r}
    bag = Path(data['capture']) / 'arrival.bag'
    sources[str(bag)] = sha(bag)
    require(sources[str(bag)] == data['bag_sha256'], 'original arrival bag changed')
    rgb = {}
    with rosbag.Bag(str(bag), 'r') as reader:
        for _, message, _ in reader.read_messages(topics=['/supervisor/camera/color/image_raw']):
            stamp = message.header.stamp.to_nsec()
            if stamp not in needed:
                continue
            require(stamp not in rgb and message.encoding == 'bgr8', 'duplicate/unsupported original RGB')
            pixels = np.frombuffer(message.data, np.uint8).reshape(message.height, message.step)
            rgb[stamp] = pixels[:, :3*message.width].reshape(message.height, message.width, 3).copy()
    require(set(rgb) == set(needed), 'source RGB frame missing')
    scale = float(data['board']['detection_scale'])
    shift = -(1.-1./scale)/2.
    output = []
    compared = 0
    for stamp, row in needed.items():
        corners, ids = t.detect_charuco_board(rgb[stamp])
        if not row['qualified_rgb']:
            require(row.get('reason') == 'fewer_than_35_charuco_corners' and
                    (ids is None or len(ids) < 35), 'rejected-row detector replay differs')
            continue
        require(ids is not None and ids.ravel().tolist() == row['corner_ids'], 'replayed corner IDs differ')
        obj, uv = t._board_points(corners, ids)
        saved = np.asarray(row['observed_corners_uv'], dtype=float)
        require(np.array_equal(np.asarray(uv).reshape(-1, 2), saved), 'replayed old-division pixels differ')
        t.runtime_model.validate_rgb_detection_region(t.last_marker_corners, corners, t.detection_roi_padding_px)
        baseline, base_rms = solve(t.runtime_model, obj, uv)
        original = np.asarray(row['T_optical_board'], dtype=float)
        matrix_error = float(np.max(np.abs(baseline-original)))
        rms_error = abs(base_rms-row['rgb_reprojection_rms_px'])
        require(matrix_error <= 1e-10 and rms_error <= 1e-10, 'uncorrected original solver parity failed')
        corrected_uv = saved + shift
        corrected, corrected_rms = solve(t.runtime_model, obj, corrected_uv)
        center = np.array([data['board']['squares'][0]*data['board']['square_m']/2,
                           data['board']['squares'][1]*data['board']['square_m']/2, 0., 1.])
        output.append(dict(source_stamp_ns=stamp, corner_ids=row['corner_ids'], corners=len(ids),
                           original_uv_sha256=json_sha(row['observed_corners_uv']),
                           observed_corners_uv_corrected=corrected_uv.tolist(),
                           pixel_delta_minmax=[float((corrected_uv-saved).min()), float((corrected_uv-saved).max())],
                           uncorrected_matrix_max_abs_error=matrix_error,
                           uncorrected_rms_absolute_error_px=rms_error,
                           T_optical_board_original=original.tolist(), T_optical_board_uncorrected=baseline.tolist(),
                           T_optical_board_corrected=corrected.tolist(),
                           T_base_optical=row['T_base_optical'],
                           original_rms_px=base_rms, corrected_rms_px=corrected_rms,
                           translation_delta_mm=((corrected[:3, 3]-baseline[:3, 3])*1000).tolist(),
                           translation_delta_norm_mm=float(np.linalg.norm(corrected[:3, 3]-baseline[:3, 3])*1000),
                           rotation_delta_deg=angle(corrected[:3, :3]@baseline[:3, :3].T),
                           board_center_delta_norm_mm=float(np.linalg.norm(((corrected-baseline)@center)[:3])*1000)))
        compared += 1
    require(compared == data['qualified_rgb_frames'], 'qualified rows omitted')
    result = dict(station=index, source=str(path), scale=scale, pixel_shift_per_axis=shift,
                  detection_replayed_frames=len(needed), exact_corner_parity_frames=compared,
                  rejected_detection_replays=len(needed)-compared, geometry_fingerprint=data['geometry_fingerprint'],
                  camera_model=t.runtime_model.evidence, original_board=data['board'], rows=output,
                  translation_delta_norm_mm=stats([r['translation_delta_norm_mm'] for r in output]),
                  rotation_delta_deg=stats([r['rotation_delta_deg'] for r in output]),
                  board_center_delta_norm_mm=stats([r['board_center_delta_norm_mm'] for r in output]))
    print(json.dumps({k: v for k, v in result.items() if k not in ('camera_model', 'rows', 'original_board')}, ensure_ascii=False), flush=True)
    return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--check-only', action='store_true', help='verify in memory without writing experimental outputs')
    args = parser.parse_args()
    started = time.monotonic()
    cpu_started = time.process_time()
    cv2.setNumThreads(1)
    require(sdk.__version__ == '2.56.5', 'use the original isolated SDK wrapper')
    require(Path(sdk.__file__).parent == WT/'.runtime/realsense-2.56.5', 'unexpected SDK module origin')
    require('scipy' not in sys.modules, 'SciPy must not be imported for this analysis')
    for path, digest in [(CHECKER, CHECKER_SHA), (EXTRACTOR, EXTRACTOR_SHA)]:
        require(sha(path) == digest, 'archived extractor source mismatch')
    old = json.loads(OLD_COMPARISON.read_text())
    require(old['tracker_sha256'] == TRACKER_SHA and old['opencv_version'] == cv2.__version__, 'archived tracker binding mismatch')
    checker_ast = ast.parse(CHECKER.read_text())
    assignment = next(n for n in checker_ast.body if isinstance(n, ast.Assign) and
                      any(isinstance(target, ast.Name) and target.id == 'BOARD' for target in n.targets))
    require(isinstance(assignment.value, ast.Call) and assignment.value.func.id == 'dict', 'board declaration changed')
    board = {kw.arg: ast.literal_eval(kw.value) for kw in assignment.value.keywords}
    require(old['board'] == board, 'archive board declarations disagree')
    env, selected_lines = load_pure_tracker()
    sources = {str(p): sha(p) for p in [Path(__file__), TRACKER, CHECKER, OLD_COMPARISON, EXTRACTOR,
               WT/'tools/with_local_realsense_sdk.sh', Path(sdk.__file__),
               WT/'src/alicia_flexible_grasp_supervisor/src/alicia_flexible_grasp/vision/rgbd_rectification.py']}
    stations = [process_station(i, env, board, sources) for i in range(1, 6)]
    pairs = []
    for a, b in itertools.combinations(stations, 2):
        before, after, robot = [], [], []
        for x, y in itertools.product(a['rows'], b['rows']):
            r0, r1 = [np.asarray(r['T_optical_board_original'])[:3, :3] for r in (x, y)]
            c0, c1 = [np.asarray(r['T_optical_board_corrected'])[:3, :3] for r in (x, y)]
            a0, a1 = [np.asarray(r['T_base_optical'])[:3, :3] for r in (x, y)]
            before.append(angle(r1.T@r0)); after.append(angle(c1.T@c0)); robot.append(angle(a0.T@a1))
        pairs.append(dict(stations=[a['station'], b['station']], correlated_frame_pairs=len(before),
                          visual_angle_before_deg=stats(before), visual_angle_after_deg=stats(after),
                          paired_visual_angle_change_deg=stats(np.asarray(after)-before),
                          fixed_robot_angle_deg=stats(robot),
                          robot_minus_visual_before_deg=stats(np.asarray(robot)-before),
                          robot_minus_visual_after_deg=stats(np.asarray(robot)-after)))
    all_rows = [r for s in stations for r in s['rows']]
    result = dict(status='PASS_SOURCE_PIXEL_AND_ORIGINAL_SOLVER_PARITY',
                  scope='Five sealed manual stations; identical corner IDs/K/SDK normalized-ray SQPnP+LM; only pixel-center offset changes.',
                  physical_commands=0, ros_master_connections=0,
                  handeye_or_intrinsics_fitting_performed=False, pose_reestimation_performed=True,
                  sources_sha256=sources, selected_tracker_ast_lines=selected_lines,
                  software=dict(python=sys.version, numpy_version=np.__version__, numpy_module=np.__file__,
                                opencv_version=cv2.__version__, opencv_module=cv2.__file__,
                                sdk_version=sdk.__version__, sdk_module=sdk.__file__, scipy_imported='scipy' in sys.modules),
                  provenance=dict(checker_source_lines=dict(board=[14, 14], scale_assignment=[26, 35], saved_pixels=[39, 50, 70, 72]),
                                  saved_station_tracker_hash_missing=True,
                                  replacement_evidence='All source frames replayed in original detector/ROI order; qualified IDs and saved pixels match exactly; unchanged solver reproduces original matrices and RMS.'),
                  qualified_frames=len(all_rows),
                  original_matrix_parity_max_abs=max(r['uncorrected_matrix_max_abs_error'] for r in all_rows),
                  original_rms_parity_max_abs_px=max(r['uncorrected_rms_absolute_error_px'] for r in all_rows),
                  translation_delta_norm_mm=stats([r['translation_delta_norm_mm'] for r in all_rows]),
                  rotation_delta_deg=stats([r['rotation_delta_deg'] for r in all_rows]),
                  stations=stations, station_pairs=pairs,
                  limitations=['No new corner detection or quality gate is substituted in corrected poses; archived IDs are fixed.',
                               'Historical station JSON omitted the tracker SHA; exact all-frame replay is recorded instead of inventing this missing field.',
                               'Earlier checker comparison pins the identical tracker source but is not itself a per-station execution receipt.',
                               'Correlated frames are not independent physical poses; five physical stations remain five.',
                               'Pixel correction does not establish a physical cause of the 15 mm discrepancy or qualify any new calibration.'],
                  elapsed_seconds=time.monotonic()-started,
                  process_cpu_seconds=time.process_time()-cpu_started,
                  peak_rss_kib=resource.getrusage(resource.RUSAGE_SELF).ru_maxrss,
                  worker_count=1, opencv_threads=cv2.getNumThreads())
    for path, digest in sources.items():
        require(sha(Path(path)) == digest, 'input/source changed during analysis: '+path)
    summary = {k: result[k] for k in ['status', 'qualified_frames', 'original_matrix_parity_max_abs',
               'original_rms_parity_max_abs_px', 'translation_delta_norm_mm', 'rotation_delta_deg', 'elapsed_seconds']}
    summary['station_pair_2_4'] = next(p for p in pairs if p['stations'] == [2, 4])
    print(json.dumps(summary, ensure_ascii=False, indent=2), flush=True)
    if not args.check_only:
        root = Path('/home/zhuyupei/ssd_data')
        require(os.path.ismount(root) and OUTPUT.parent.is_dir(), 'verified SSD/output root unavailable; no fallback')
        require(root in OUTPUT.resolve().parents and OUTPUT.parent.stat().st_dev == root.stat().st_dev,
                'output storage identity mismatch')
        require(shutil.disk_usage(root).free > 32*2**20, 'insufficient output space')
        result['output_storage'] = dict(root=str(root), device=root.stat().st_dev, free_bytes=shutil.disk_usage(root).free)
        with OUTPUT.open('x') as stream:
            json.dump(result, stream, ensure_ascii=False, indent=2, allow_nan=False)
            stream.write('\n')
        print('OUTPUT', str(OUTPUT), 'SHA256', sha(OUTPUT), flush=True)


if __name__ == '__main__':
    main()
