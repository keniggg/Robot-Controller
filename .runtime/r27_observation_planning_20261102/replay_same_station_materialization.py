#!/usr/bin/python3
"""Original contact materialization on sealed measured sources, without ROS IO."""
import os
os.environ.update(OPENBLAS_NUM_THREADS='1', OMP_NUM_THREADS='1', MKL_NUM_THREADS='1',
                  PYTHONDONTWRITEBYTECODE='1', ROS_MASTER_URI='http://127.0.0.1:1')
import sys
sys.dont_write_bytecode = True
import argparse
from collections.abc import Mapping
from dataclasses import fields, is_dataclass, replace
import hashlib
import importlib.util
import json
from pathlib import Path
import socket
import threading
import time
from types import SimpleNamespace as NS

W = Path(__file__).resolve().parents[2]
E = Path('/home/zhuyupei/ssd_data/实验记录/Robot-Controller')
M = E / 'maintenance/r27_observation_planning_20261102'
R = E / 'grasp_records/20261103T025529.161826Z_54359984afd84f80bec797100fda061a'
sys.path[:0] = [str(W / 'tools'), str(W / 'src/alicia_grasp_modes/src'),
    str(W / 'src/alicia_flexible_grasp_supervisor/src'),
    str(W / 'devel/lib/python3/dist-packages'), '/opt/ros/noetic/lib/python3/dist-packages']
os.environ['ROS_PACKAGE_PATH'] = str(W / 'src') + ':/opt/ros/noetic/share'

def forbidden(*args, **kwargs):
    raise RuntimeError('Offline materialization forbids ROS, network and motion IO')

class OfflineSocket(socket.socket):
    def __new__(cls, *args, **kwargs):
        forbidden()

socket.socket = OfflineSocket
import numpy as np
import rospy
for name in ('init_node', 'get_param', 'get_param_cached', 'set_param', 'Publisher',
             'Subscriber', 'Service', 'ServiceProxy', 'wait_for_service'):
    setattr(rospy, name, forbidden)
from experiment_storage import select
from alicia_flexible_grasp.vision.multiview_surface import (
    FusedTargetSurface, SurfaceView, fused_surface_from_view)
from alicia_flexible_grasp.vision.target_observation import TargetTrackIdentity
from alicia_flexible_grasp.grasp.gripper_geometry import GripperGeometry
from alicia_flexible_grasp.grasp.tabletop_geometry_candidates import TabletopGeometryConfig
from alicia_flexible_grasp.grasp.adaptive_stage_profiles import AdaptiveStageLimits
from alicia_grasp_modes.observe_return_visual import measured_bilateral_view_gaps

def sha(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()

def array_sha(value):
    return hashlib.sha256(np.ascontiguousarray(value).tobytes()).hexdigest()

def plain(value):
    if isinstance(value, Mapping):
        return {str(k): plain(v) for k, v in value.items()}
    if isinstance(value, (tuple, list)):
        return [plain(v) for v in value]
    if isinstance(value, np.ndarray):
        return value.tolist()
    if isinstance(value, np.generic):
        return value.item()
    if is_dataclass(value):
        return {field.name: plain(getattr(value, field.name)) for field in fields(value)}
    return value

def geometry(meta, points):
    result = NS(**{k: (np.array(v) if k in ('center_base', 'axes_base', 'size_xyz_m',
                      'support_normal_base') else v) for k, v in meta.items()})
    result.ok, result.object_points_base = True, points
    assert array_sha(points) == meta['object_points_sha256']
    return result

def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--name', required=True)
    args = parser.parse_args()
    assert sys.flags.no_user_site and not sys.flags.optimize
    assert Path(args.name).name == args.name and args.name not in ('.', '..')
    output = M / 'planner_analysis' / args.name
    storage = select('ssd')
    binding = storage.validate(output)
    assert not output.exists()
    output.mkdir()
    source = M / 'evidence_compare/same_station_registered_enclosure_r1/request_310.json'
    current = json.loads(source.read_text())
    initial_source = M / 'evidence_compare/same_station_registered_r3/request_1.json'
    initial = json.loads(initial_source.read_text())
    audit_path = R / 'keyframes_audits/33691ba8a5e0c2eec84f69fb5d1c4f238fc4d0bd9361770f93320680059b38f6.json'
    audit = json.loads(audit_path.read_text())
    parameter_path = E / 'ros_log/full_latest_r26_manual_20261102_r1/startup_configuration.json'
    parameters = json.loads(parameter_path.read_text())['parameters']
    prefix = '/grasp_6d/remote/'
    cfg = {k[len(prefix):]: v for k, v in parameters.items() if k.startswith(prefix)}
    initial_arrays = np.load(initial['arrays_path'])
    current_arrays = np.load(current['arrays_path'])
    registered_arrays = np.load(current['registered_arrays_path'])
    for record, key in ((initial, 'arrays'), (current, 'arrays'), (current, 'registered_arrays')):
        assert sha(record[key + '_path']) == record[key + '_sha256']
    identity = TargetTrackIdentity(audit['target_epoch'], audit['observe_return']['target_track_id'])
    initial_geometry = geometry(initial['geometry'], initial_arrays['object_points_base'])
    current_geometry = geometry(current['geometry'], current_arrays['object_points_base'])
    enclosed_geometry = geometry(current['enclosed_geometry'], registered_arrays['enclosed_object_points_base'])
    stamp = initial['source_stamps_ns'][-1]
    clearance = audit['remote_diagnostics']['tabletop_geometry']['regular_box_inference']['edge_clearance_px']
    reference = SurfaceView(identity, stamp, initial_geometry.object_points_base,
        initial_geometry.support_normal_base, initial_geometry.support_offset_m, clearance)
    saved = fused_surface_from_view(reference, voxel_size_m=cfg['target_cloud_voxel_size_m'])
    surface = FusedTargetSurface(identity, registered_arrays['points_base'],
        registered_arrays['view_indices'], tuple(current['registered_measurement']['source_view_stamps_ns']),
        view_sources=tuple(tuple(v) for v in current['view_sources']))
    assert array_sha(surface.points_base) == current['registered_surfaces_sha256']['snapshot_frame']
    correction = np.asarray(current['registration']['transform_base'])
    inverse = np.linalg.inv(correction)
    snapshot_reference = replace(reference,
        points_base=reference.points_base.dot(inverse[:3, :3].T) + inverse[:3, 3],
        support_normal_base=correction[:3, :3].T.dot(reference.support_normal_base),
        support_offset_m=float(reference.support_offset_m + reference.support_normal_base.dot(correction[:3, 3])))
    path = W / 'src/alicia_grasp_modes/scripts/mode_aware_remote_grasp6d.py'
    spec = importlib.util.spec_from_file_location('r27_offline_materialization_mode', path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    node = object.__new__(module.ModeAwareRemoteGrasp6DNode)
    node._mode_selection = dict(audit['grasp_mode_selection'])
    node._observe_return_phase = 'initial_contact'
    node.near_field_planning_active = True
    node._geometry_state_lock = threading.RLock()
    node._regular_box_snapshot = None
    node.tabletop_geometry_enabled = cfg['tabletop_geometry_candidates/enabled']
    node.tabletop_geometry_config = TabletopGeometryConfig(**{
        field.name: (cfg['tabletop_geometry_candidates/' + field.name]
            if 'tabletop_geometry_candidates/' + field.name in cfg else
            cfg['gripper_geometry/' + field.name])
        for field in fields(TabletopGeometryConfig)
        if 'tabletop_geometry_candidates/' + field.name in cfg or 'gripper_geometry/' + field.name in cfg})
    node.gripper_geometry = GripperGeometry(cfg['gripper_geometry/max_inner_gap_m'],
        cfg['gripper_geometry/width_safety_margin_per_side_m'],
        np.asarray(cfg['gripper_geometry/finger_box_xyz_m']),
        np.asarray(cfg['gripper_geometry/palm_box_xyz_m']),
        cfg['tabletop_geometry_candidates/min_finger_support_clearance_m'])
    node.opening_fit_clearance_each_side_m = cfg['gripper_geometry/opening_fit_clearance_each_side_m']
    node.gripper_tool_jaw_axis = cfg['gripper_geometry/tool_jaw_axis']
    node.gripper_tool_finger_length_axis = cfg['gripper_geometry/tool_finger_length_axis']
    node.candidate_min_downward_approach_cos = cfg['candidate_min_downward_approach_cos']
    node.candidate_max_final_approach_lateral_m = cfg['candidate_max_final_approach_lateral_m']
    node.adaptive_stage_limits = AdaptiveStageLimits(**{field.name: cfg['adaptive_stage_generation/' + field.name]
        for field in fields(AdaptiveStageLimits) if 'adaptive_stage_generation/' + field.name in cfg})
    node._runtime_execution_position_error_m = lambda: 0.0
    original_tabletop = audit['remote_diagnostics']['tabletop_geometry']
    assert all(p['execution_position_error_m'] == 0.0 for p in original_tabletop['adaptive_stage_profiles'])
    initial_quality = NS(depth_mad_m=original_tabletop['depth_spatial_mad_m'],
                         depth_repeatability_m=original_tabletop['depth_repeatability_m'])
    trials = (('initial_recorded', initial_geometry, (saved, reference), initial_quality,
               initial_arrays['T_base_optical'][:3, 3]),
              ('registered_current_raw_geometry', current_geometry, (surface, snapshot_reference),
               NS(**current['snapshot_quality']), current_arrays['T_base_optical'][:3, 3]),
              ('registered_current_enclosed_geometry', enclosed_geometry, (surface, snapshot_reference),
               NS(**current['snapshot_quality']), current_arrays['T_base_optical'][:3, 3]))
    result = dict(schema=1, purpose='offline_original_physical_materialization_not_contact_authority',
        storage_binding=binding, ros_node_initialized=False, network_or_device_calls=False,
        execution_authority=False, original_candidate_methods_unchanged=True,
        stage_scope='tabletop full physical materialization; downstream local screening/MoveIt not executed',
        execution_error_basis='recorded initial profiles are zero; same stationary acquisition has no executed motion',
        source_files={str(p): sha(p) for p in (Path(__file__), path,
            W / 'src/alicia_flexible_grasp_supervisor/scripts/remote_grasp6d_node.py',
            source, initial_source, audit_path, parameter_path)},
        resource=dict(cpu_affinity_count=len(os.sched_getaffinity(0)), loadavg=os.getloadavg(),
                      workers=1, numerical_threads=1), rows=[])
    for name, estimate, frozen, quality, origin in trials:
        node._snapshot_multiview_surface = lambda frozen=frozen: frozen
        start_wall, start_cpu = time.monotonic(), time.thread_time()
        candidates, diagnostics = node._generate_tabletop_candidates(estimate, NS(quality=quality), True)
        elapsed = dict(wall_sec=time.monotonic() - start_wall, thread_cpu_sec=time.thread_time() - start_cpu)
        gaps = measured_bilateral_view_gaps(dict(tabletop_geometry=diagnostics), estimate,
            node.tabletop_geometry_config, frozen[0], node.gripper_geometry, origin)
        row = dict(name=name, timing=elapsed, diagnostics=plain(diagnostics),
            candidates=plain(candidates), gaps=plain(gaps),
            geometry=plain({k: getattr(estimate, k) for k in ('center_base', 'axes_base', 'size_xyz_m',
                'support_normal_base', 'support_offset_m')}),
            object_points_sha256=array_sha(estimate.object_points_base),
            surface_points_sha256=array_sha(frozen[0].points_base))
        if name == 'initial_recorded':
            compared = ('proposal_count', 'materialized_count', 'materialized_total_count',
                'rejection_counts', 'contact_boundary_profiles', 'adaptive_stage_profiles',
                'proposal_reach_rejections')
            row['recorded_exact_comparison'] = {key: plain(diagnostics[key]) == original_tabletop[key]
                for key in compared}
            assert all(row['recorded_exact_comparison'].values()), row['recorded_exact_comparison']
        result['rows'].append(row)
        (output / (name + '.json')).write_text(json.dumps(row, ensure_ascii=False, indent=2, allow_nan=False) + '\n')
        print(json.dumps(dict(name=name, materialized_count=len(candidates),
            proposal_count=diagnostics['proposal_count'], timing=elapsed,
            rejections=diagnostics['rejection_counts']), ensure_ascii=False), flush=True)
    storage.validate(output, expected=binding)
    result['source_unchanged_after'] = all(sha(p) == digest for p, digest in result['source_files'].items())
    assert result['source_unchanged_after'] and not rospy.core.is_initialized()
    (output / 'result.json').write_text(json.dumps(result, ensure_ascii=False, indent=2, allow_nan=False) + '\n')
    print(json.dumps(dict(result=str(output / 'result.json'), sha256=sha(output / 'result.json'))), flush=True)

if __name__ == '__main__':
    main()
