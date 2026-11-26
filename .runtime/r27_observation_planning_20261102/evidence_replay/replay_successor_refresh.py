"""Sealed 310 -> 312 production-helper numerics; never live authority or I/O."""
import os
os.environ.update(OPENBLAS_NUM_THREADS='1', OMP_NUM_THREADS='1', MKL_NUM_THREADS='1')
import argparse
import copy
from dataclasses import fields
import hashlib
import importlib.util
import itertools
import json
from pathlib import Path
import socket
import sys
import time
from types import SimpleNamespace as NS

W = Path(__file__).resolve().parents[3]
B = Path('/home/zhuyupei/ssd_data/实验记录/Robot-Controller')
E = B / 'maintenance/r27_observation_planning_20261102/evidence_compare'
sys.path[:0] = [str(W / 'tools'), str(W / 'src/alicia_grasp_modes/src'),
    str(W / 'src/alicia_flexible_grasp_supervisor/src'),
    str(W / 'devel/lib/python3/dist-packages'), '/opt/ros/noetic/lib/python3/dist-packages']
os.environ['ROS_PACKAGE_PATH'] = str(W / 'src') + ':/opt/ros/noetic/share'
from experiment_storage import select

def forbidden(*args, **kwargs):
    raise RuntimeError('Sealed successor replay forbids network, ROS runtime and devices')

class OfflineSocket(socket.socket):
    def __new__(cls, *args, **kwargs):
        forbidden()

socket.socket = OfflineSocket
import numpy as np
import rospy
for method in ('init_node', 'get_param', 'get_param_cached', 'set_param', 'Publisher',
               'Subscriber', 'Service', 'ServiceProxy', 'wait_for_service'):
    setattr(rospy, method, forbidden)
from alicia_flexible_grasp.vision.object_geometry import GeometryEstimate
from alicia_flexible_grasp.vision.multiview_surface import SurfaceView, fused_surface_from_view, RegistrationConfig
from alicia_flexible_grasp.vision.target_observation import TargetTrackIdentity, TargetObservation
from alicia_flexible_grasp.grasp.gripper_geometry import GripperGeometry
from alicia_flexible_grasp.grasp.tabletop_geometry_candidates import TabletopGeometryConfig
from alicia_flexible_grasp.grasp.adaptive_stage_profiles import AdaptiveStageLimits
from alicia_grasp_modes.observation_source_refresh import (
    registered_measurement, materialize_measured_source, capture_materialization_configuration, audit_value)
from alicia_grasp_modes.observation_information_uncertainty import (
    observation_information_uncertainty_m, observation_predicted_gain_evidence,
    bound_observation_predicted_gain_target_m)

def sha(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()

def ah(array):
    return hashlib.sha256(np.ascontiguousarray(array).tobytes()).hexdigest()

def read_row(relative):
    path = E / relative
    value = json.loads(path.read_text())
    assert sha(value['arrays_path']) == value['arrays_sha256']
    with np.load(value['arrays_path']) as loaded:
        arrays = {key: loaded[key].copy() for key in loaded.files}
    assert ah(arrays['object_points_base']) == value['geometry']['object_points_sha256']
    if 'support_inlier_ratio' not in value['geometry']:
        # The older initial fixture supplies only the SurfaceView reference;
        # never invent a missing inlier ratio or admit it to enclosure.
        geometry = NS(object_points_base=arrays['object_points_base'],
            **{key: np.asarray(value['geometry'][key]) for key in (
                'center_base', 'axes_base', 'size_xyz_m', 'support_normal_base')},
            support_offset_m=value['geometry']['support_offset_m'])
    else:
        geometry = GeometryEstimate(ok=True, failure_code='', failure_reason='',
            object_points_base=arrays['object_points_base'], **{key: value['geometry'][key] for key in (
                'center_base', 'axes_base', 'size_xyz_m', 'support_normal_base',
                'support_offset_m', 'support_inlier_ratio', 'source_mode')})
    return value, arrays, geometry

def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--name', required=True)
    parser.add_argument('--verify-against')
    args = parser.parse_args()
    assert sys.flags.no_user_site and not sys.flags.optimize
    assert Path(args.name).name == args.name and args.name not in ('.', '..')
    output = E / args.name
    storage = select('ssd'); binding = storage.validate(output)
    assert not output.exists()
    helper_path = W / 'src/alicia_grasp_modes/src/alicia_grasp_modes/observation_source_refresh.py'
    mode_path = W / 'src/alicia_grasp_modes/scripts/mode_aware_remote_grasp6d.py'
    original_path = W / 'src/alicia_flexible_grasp_supervisor/scripts/remote_grasp6d_node.py'
    metadata_path = E / 'request310_312_observation_metadata_r1/result.json'
    initial, initial_arrays, initial_geometry = read_row('same_station_registered_r3/request_1.json')
    current, current_arrays, current_geometry = read_row('same_station_registered_enclosure_r1/request_310.json')
    successor, successor_arrays, successor_geometry = read_row('same_station_request312_r1/request_312.json')
    metadata = {row['request_id']: row for row in json.loads(metadata_path.read_text())['records']}
    initial_audit_path = B / 'grasp_records/20261103T025529.161826Z_54359984afd84f80bec797100fda061a/keyframes_audits/33691ba8a5e0c2eec84f69fb5d1c4f238fc4d0bd9361770f93320680059b38f6.json'
    audit = json.loads(initial_audit_path.read_text())
    parameter_path = B / 'ros_log/full_latest_r26_manual_20261102_r1/startup_configuration.json'
    params = json.loads(parameter_path.read_text())['parameters']
    prefix = '/grasp_6d/remote/'
    cfg = {key[len(prefix):]: value for key, value in params.items() if key.startswith(prefix)}
    files = [Path(__file__), helper_path, mode_path, original_path, metadata_path,
             initial_audit_path, parameter_path]
    source_hashes = {str(path): sha(path) for path in files}
    spec = importlib.util.spec_from_file_location('r27_successor_refresh_mode', mode_path)
    module = importlib.util.module_from_spec(spec); spec.loader.exec_module(module)
    original = module.original
    node = object.__new__(module.ModeAwareRemoteGrasp6DNode)
    node._mode_selection = dict(audit['grasp_mode_selection'])
    node._observe_return_phase = 'initial_contact'
    node.near_field_planning_active = True
    node.tabletop_geometry_enabled = cfg['tabletop_geometry_candidates/enabled']
    node.tabletop_geometry_config = TabletopGeometryConfig(**{
        field.name: (cfg['tabletop_geometry_candidates/' + field.name]
            if 'tabletop_geometry_candidates/' + field.name in cfg else cfg['gripper_geometry/' + field.name])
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
    assert all(profile['execution_position_error_m'] == 0.0 for profile in
        audit['remote_diagnostics']['tabletop_geometry']['adaptive_stage_profiles'])
    configuration = capture_materialization_configuration(node)
    identity = TargetTrackIdentity(audit['target_epoch'], audit['observe_return']['target_track_id'])
    reference = SurfaceView(identity, initial['source_stamps_ns'][-1],
        initial_geometry.object_points_base, initial_geometry.support_normal_base,
        initial_geometry.support_offset_m,
        audit['remote_diagnostics']['tabletop_geometry']['regular_box_inference']['edge_clearance_px'])
    saved = (fused_surface_from_view(reference, voxel_size_m=cfg['target_cloud_voxel_size_m']), reference)
    registration_cfg = RegistrationConfig(**{key[len('multiview/'):]: value
        for key, value in cfg.items() if key.startswith('multiview/')})
    def observation(row, geometry):
        meta = metadata[row['request_id']]
        return TargetObservation(identity=identity, stamp_ns=row['source_stamps_ns'][-1],
            frame_id=meta['observation_base_frame'], points_base=geometry.object_points_base,
            support_normal_base=geometry.support_normal_base, support_offset_m=geometry.support_offset_m,
            bbox_xywh=tuple(meta['bbox_xywh']), image_shape_hw=tuple(meta['image_shape_hw']),
            edge_clearance_px=meta['edge_clearance_px'], source_kind=meta['source_kind'],
            source_label=meta['source_label'])
    def register(saved, row, geometry):
        return registered_measurement(saved, observation(row, geometry), geometry,
            config=registration_cfg, voxel_size_m=cfg['target_cloud_voxel_size_m'],
            max_size_m=.6, max_height_m=.5, evidence_type=original.RegistrationEvidence,
            snapshot_surface_values=original.RemoteGrasp6DNode._snapshot_surface_values)
    def snapshot(row):
        return NS(ok=True, stamp_ns=row['source_stamps_ns'][-1],
            sample_stamp_ns=tuple(row['source_stamps_ns']), target_identity=identity,
            quality=NS(**row['snapshot_quality']))
    def summary(measurement):
        geometry = measurement.geometry
        return dict(registration=audit_value(measurement.evidence.result),
            enclosure=audit_value(measurement.enclosure),
            reference_surface_sha256=ah(measurement.surface.points_base),
            snapshot_surface_sha256=ah(measurement.snapshot_surface.points_base),
            view_stamps_ns=list(measurement.surface.view_stamps_ns),
            view_sources=audit_value(measurement.surface.view_sources),
            geometry=audit_value({key: getattr(geometry, key) for key in (
                'center_base', 'axes_base', 'size_xyz_m', 'support_normal_base',
                'support_offset_m', 'support_inlier_ratio', 'source_mode')}),
            geometry_points_sha256=ah(geometry.object_points_base))
    started, cpu0 = time.monotonic(), time.process_time()
    measured310 = register(saved, current, current_geometry)
    with np.load(current['registered_arrays_path']) as old:
        assert np.array_equal(measured310.surface.points_base, old['reference_points_base'])
        assert np.array_equal(measured310.snapshot_surface.points_base, old['points_base'])
        assert np.array_equal(measured310.geometry.object_points_base, old['enclosed_object_points_base'])
    candidates, diagnostics, profiles, uncertainty, gaps = materialize_measured_source(
        type(node), configuration, measured310, snapshot(current),
        selection=node._mode_selection, receipt={}, contact_phase='initial_contact',
        execution_position_error_m=0.0, camera_origin=current_arrays['T_base_optical'][:3, 3])
    assert not candidates and diagnostics['materialized_count'] == 0
    source310_binding = dict(request_id=310, generation=current['source_metric']['generation'],
        target_epoch=identity.epoch, target_track_id=identity.track_id,
        snapshot_stamp_ns=current['source_stamps_ns'][-1])
    predicted = observation_predicted_gain_evidence(profiles, snapshot(current), source310_binding)
    target = bound_observation_predicted_gain_target_m(predicted, source310_binding)
    measured312 = register((measured310.surface, measured310.reference), successor, successor_geometry)
    assert tuple(measured312.surface.view_stamps_ns) == tuple(measured310.surface.view_stamps_ns) + (successor['source_stamps_ns'][-1],)
    side_uncertainty = observation_information_uncertainty_m(node._adaptive_stage_profiles(
        measured312.geometry, snapshot(successor)))
    derived = dict(trigger_depth_uncertainty_m=uncertainty,
        source_optical_side_uncertainty_m=side_uncertainty, predicted_gain_target_m=target)
    # These checks bind the pre-existing numeric replay's defaults to actual
    # production profiles; they are assertions, never a profile/gate override.
    assert derived == dict(trigger_depth_uncertainty_m=.003,
        source_optical_side_uncertainty_m=.003, predicted_gain_target_m=.002), derived
    base_path = E / 'request312_enclosed_prior310_gaps_source_r1/source.json'
    base = json.loads(base_path.read_text())
    with np.load(base_path.parent/'source.npz') as data:
        arrays = {key: data[key].copy() for key in data.files}
    assert sha(base_path.parent/'source.npz') == base['source_npz_sha256']
    geometry = measured312.geometry
    arrays['center_base'] = np.asarray(geometry.center_base)
    arrays['corners_base'] = (geometry.center_base +
        (np.asarray(list(itertools.product((-.5,.5),repeat=3))) * geometry.size_xyz_m) @ geometry.axes_base.T)
    meta = copy.deepcopy(base)
    meta['gaps'] = audit_value(gaps)
    meta['source']['geometry'] = dict(support_normal_base=geometry.support_normal_base.tolist(),
        support_offset_m=geometry.support_offset_m, R_base_obb=geometry.axes_base.tolist(),
        obb_size_xyz_m=geometry.size_xyz_m.tolist())
    meta.update(enclosure_audit=audit_value(measured312.enclosure), registration=audit_value(measured312.evidence.result),
        actual_profile_derived_fk_inputs=derived, gaps_kind='production_helper_prior310_measured_gaps',
        source_comparison_kind='actual sealed 312 RGB-D/TF/arrival; production helper initial-to-310 then saved310-to-312 ICP/enclosure; measured 310 gaps and profiles retained with original stamps',
        all_array_hashes_exact=False, source_clock_or_input_freshness_authority=False)
    meta['prior_gaps_binding'] = dict(source_binding=source310_binding,
        strictly_later_source_frame=True, source_time_difference_sec=(successor['source_stamps_ns'][-1]-current['source_stamps_ns'][-1])/1e9,
        production_helper_profiles=audit_value(profiles), predicted_gain_evidence=predicted,
        recorded_historical_request_status=successor['source_metric']['status'],
        live_freshness_restored=False, execution_authority=False)
    result = dict(schema=1, kind='actual_successor_frame_production_helper_numerical_replay',
        storage_binding=binding, source_files=source_hashes,
        first_refresh310=summary(measured310), successor312=summary(measured312),
        source310_materialization=audit_value(diagnostics), source310_actual_gaps=audit_value(gaps),
        profile_derived_fk_inputs=derived, source310_exact_sealed_surfaces_and_enclosure=True,
        source310_actual_camera_origin=current_arrays['T_base_optical'][:3,3].tolist(),
        old_diagnostic_camera_origin=current['enclosed_registered_measurement']['gaps'][0]['initial_camera_origin_base_m'],
        wall_sec=time.monotonic()-started, cpu_sec=time.process_time()-cpu0,
        execution_authority=False, ros_node_initialized=rospy.core.is_initialized(),
        full_node_lifecycle_replayed=False, source_live_freshness_restored=False,
        physical_grasp_success=False, complete_path_checked=False)
    assert not result['ros_node_initialized']
    result['source_unchanged_after'] = all(sha(path) == digest for path,digest in source_hashes.items())
    assert result['source_unchanged_after']
    if args.verify_against:
        assert Path(args.verify_against).name == args.verify_against and args.verify_against not in ('.', '..')
        existing_path = E / args.verify_against / 'source.json'
        existing = json.loads(existing_path.read_text())
        assert sha(existing_path.parent/'source.npz') == existing['source_npz_sha256']
        with np.load(existing_path.parent/'source.npz') as data:
            array_exact = {key: (key in data and data[key].dtype == value.dtype
                and np.array_equal(data[key],value)) for key,value in arrays.items()}
            assert set(data.files)==set(arrays) and all(array_exact.values()), array_exact
        keys = ('source','gaps','current_joint_positions','joint_error_bounds_rad',
                'endpoint_error_bounds_rad','arrival_audit','opening_width_m',
                'actual_profile_derived_fk_inputs','prior_gaps_binding','model_sha256')
        fields_exact = {key: meta[key] == existing[key] for key in keys}
        assert all(fields_exact.values()), fields_exact
        compact = dict(schema=1,kind='final_helper_exact_numeric_input_equivalence',
            storage_binding=binding,source_files=source_hashes,
            existing_source_metadata_path=str(existing_path),existing_source_metadata_sha256=sha(existing_path),
            existing_source_npz_sha256=existing['source_npz_sha256'],arrays_exact=array_exact,
            metadata_fields_exact=fields_exact,source310_exact_sealed_surfaces_and_enclosure=True,
            source310_materialized_count=len(candidates),source310_proposal_count=diagnostics['proposal_count'],
            source310_gap_count=len(gaps),source312_provenance=list(measured312.surface.view_stamps_ns),
            profile_derived_inputs=derived,wall_sec=result['wall_sec'],cpu_sec=result['cpu_sec'],
            source_unchanged_after=True,FK_search_repeated=False,execution_authority=False,
            physical_grasp_success=False,full_node_lifecycle_replayed=False,source_live_freshness_restored=False)
        storage.validate(output,expected=binding);output.mkdir();path=output/'result.json'
        path.write_text(json.dumps(compact,ensure_ascii=False,indent=2,allow_nan=False)+'\n')
        print(json.dumps(dict(output=str(output),result_sha256=sha(path),helper_sha256=source_hashes[str(helper_path)],
            all_arrays_and_metadata_exact=True,FK_search_repeated=False,wall_sec=result['wall_sec'],cpu_sec=result['cpu_sec']),ensure_ascii=False))
        return
    storage.validate(output,expected=binding);output.mkdir()
    path = output/'result.json';path.write_text(json.dumps(result,ensure_ascii=False,indent=2,allow_nan=False)+'\n')
    meta['source_audit_path'] = str(path);meta['source_audit_sha256'] = sha(path)
    np.savez_compressed(output/'source.npz',**arrays);meta['source_npz_sha256']=sha(output/'source.npz')
    (output/'source.json').write_text(json.dumps(meta,ensure_ascii=False,indent=2,allow_nan=False)+'\n')
    print(json.dumps(dict(output=str(output),result_sha256=sha(path),source_sha256=sha(output/'source.json'),
        source_npz_sha256=meta['source_npz_sha256'],helper_sha256=source_hashes[str(helper_path)],
        materialized_count=len(candidates),gaps=len(gaps),derived=derived,
        source_view_stamps=measured312.surface.view_stamps_ns,wall_sec=result['wall_sec'],cpu_sec=result['cpu_sec']),ensure_ascii=False))

if __name__ == '__main__':
    main()
