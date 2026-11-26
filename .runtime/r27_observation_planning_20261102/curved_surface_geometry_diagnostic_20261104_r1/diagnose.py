"""Original complete-cloud registration, offline candidate evidence only."""
from dataclasses import asdict
from pathlib import Path
import hashlib
import json
import os
import resource
import sys
import time

import numpy as np

from alicia_flexible_grasp.vision.target_observation import TargetTrackIdentity
from alicia_flexible_grasp.vision.multiview_surface import (
    RegistrationConfig, SurfaceView, register_surface_view)


W = Path('/home/zhuyupei/alicia_wa_full/.worktrees/protocol-v3-upgrade')
D = Path('/home/zhuyupei/ssd_data/实验记录/Robot-Controller/maintenance/r27_observation_planning_20261102/measurement_identity_replay_20261104_r1')
OUT = D/'curved_surface_geometry_diagnostic_r1'
started = time.monotonic()


def sha(raw):
    return hashlib.sha256(raw).hexdigest()


def normal(value):
    if isinstance(value, np.ndarray):
        return value.tolist()
    if isinstance(value, np.generic):
        return value.item()
    raise TypeError(type(value).__name__)


manifest = json.loads((OUT/'diagnostic_manifest.json').read_bytes())
for row in manifest['inputs']:
    assert sha(Path(row['path']).read_bytes()) == row['sha256'], row['path']
assert sha(Path(__file__).read_bytes()) == manifest['driver']['sha256']
comparison = json.loads(Path(manifest['comparison']['path']).read_bytes())
configuration = json.loads(Path(manifest['configuration']['path']).read_bytes())['parameters']
prefix = '/grasp_6d/remote/multiview/'
configured = {key[len(prefix):]: value for key, value in configuration.items()
              if key.startswith(prefix)}
assert set(configured) == set(RegistrationConfig.__dataclass_fields__)
config = RegistrationConfig(**configured)
requests = json.loads(Path(manifest['measurement_requests']['path']).read_bytes())
request = next(row['payload'] for row in requests if row['payload']['state'] == 'requalifying')
identity = TargetTrackIdentity(request['target_epoch'], request['target_track_id'])
sources = [next(row for row in comparison['sources'] if row['source_stamp_ns'] == stamp)
           for stamp in manifest['source_stamps_ns']]
views, inputs = [], []
for row in sources:
    cloud_path = Path(row['point_cloud']['path'])
    assert sha(cloud_path.read_bytes()) == row['point_cloud']['sha256']
    with np.load(cloud_path, allow_pickle=False) as archive:
        points = archive['points_base_m']
        uv = archive['uv']
        measured = archive['measured_mask']
    assert sha(points.tobytes()) == row['array_sha256']['complete_points_base']
    assert len(points) == row['counts']['complete_original_foreground']
    assert len(points) == len(uv) == np.count_nonzero(measured)
    mask_row = next(value for key, value in row['files'].items() if 'mask' in key)
    mask = np.load(mask_row['path'], allow_pickle=False)
    yy, xx = np.nonzero(mask)
    edge = min(int(xx.min()), int(yy.min()), mask.shape[1]-1-int(xx.max()),
               mask.shape[0]-1-int(yy.max()))
    plane = np.asarray(row['support_plane_used_by_original_refine'], dtype=float)
    assert plane.shape == (4,)
    view = SurfaceView(identity, row['source_stamp_ns'], points,
                       plane[:3], float(plane[3]), edge)
    assert np.array_equal(view.points_base, points)
    views.append(view)
    inputs.append(dict(source_stamp_ns=row['source_stamp_ns'], role=row['role'],
        point_cloud=row['point_cloud'], complete_point_count=len(points),
        original_algorithm_exact_unique_point_count=len(np.unique(points, axis=0)),
        points_sha256=sha(view.points_base.tobytes()),
        support_plane=plane.tolist(), whole_mask_edge_clearance_px=edge,
        no_matched_subset_or_outlier_deletion=True,
        original_foreground_definition=row['original_measured_definition'],
        source_evidence=row['source_evidence']))

original_file = str(W/'src/alicia_flexible_grasp_supervisor/src/alicia_flexible_grasp/vision/multiview_surface.py')
calls = {}
final_locals = {}


def profile(frame, event, arg):
    if frame.f_code.co_filename != original_file:
        return
    name = frame.f_code.co_name
    if event == 'call':
        calls[name] = calls.get(name, 0) + 1
    elif event == 'return' and name == 'register_surface_view':
        final_locals['iterations_attempted'] = frame.f_locals.get('_iteration', -1) + 1
    elif event == 'return' and name == 'evaluate_registration_transform':
        for key in ('normal_angle', 'support_plane_separation', 'inlier_count',
                    'overlap', 'rmse', 'yaw_deg', 'translation_m'):
            if key in frame.f_locals:
                final_locals[key] = frame.f_locals[key]


sys.setprofile(profile)
call_start = time.monotonic()
result = register_surface_view(views[0], views[1], config)
call_elapsed = time.monotonic()-call_start
sys.setprofile(None)

gate_specs = [
    ('support_normal', 'normal_angle', 'maximum_support_normal_angle_deg', '<='),
    ('support_offset', 'support_plane_separation', 'maximum_support_offset_delta_m', '<='),
    ('maximum_point_displacement', 'translation_m', 'maximum_translation_m', '<='),
    ('yaw', 'yaw_deg', 'maximum_yaw_deg', '<='),
    ('inliers', 'inlier_count', 'minimum_inliers', '>='),
    ('overlap', 'overlap', 'minimum_overlap_fraction', '>='),
    ('rmse', 'rmse', 'maximum_rmse_m', '<='),
]
ledger = []
for name, metric, limit, operator in gate_specs:
    value = final_locals.get(metric)
    bound = getattr(config, limit)
    ok = None if value is None else bool(value <= bound if operator == '<=' else value >= bound)
    ledger.append(dict(gate=name, metric=value, limit=bound, comparison=operator,
        numerical_bound_satisfied=ok,
        semantics='Recorded original evaluator locals; original result.code retains short-circuit decision.'))

loaded = {}
release = json.loads(Path(manifest['release']['path']).read_bytes())
for module in list(sys.modules.values()):
    value = getattr(module, '__file__', None)
    if not value:
        continue
    path = Path(value).resolve()
    try:
        relative = str(path.relative_to(W))
    except ValueError:
        continue
    if path.suffix != '.py' or path == Path(__file__).resolve():
        continue
    digest = sha(path.read_bytes())
    assert release['source_sha256'].get(relative) == digest, relative
    loaded[relative] = digest
for view, before in zip(views, inputs):
    assert sha(view.points_base.tobytes()) == before['points_sha256']
for row in manifest['inputs']:
    assert sha(Path(row['path']).read_bytes()) == row['sha256'], row['path']
ros_modules = [name for name in sys.modules if name.split('.')[0] in ('rospy','rosbag','rosgraph','rospkg')]
assert not ros_modules
usage = resource.getrusage(resource.RUSAGE_SELF)
report = dict(schema=1, kind='original_complete_cloud_geometric_proposal_diagnostic',
    offline_only=True, production_source_modified=False, settings_modified=False,
    ROS_or_device_calls=False, loaded_ros_modules=ros_modules, inputs=inputs,
    registration_config=configured, configuration=manifest['configuration'],
    pending_identity_binding=dict(target_epoch=identity.epoch, target_track_id=identity.track_id,
        selection=request['selection'], lease_id=request['lease_id'], session_id=request['session_id'],
        role='Pending comparison association token only; not a current identity qualification.'),
    current_identity_qualified=False, appearance_match=False,
    geometry_result=asdict(result), registration_elapsed_sec=call_elapsed,
    original_function_call_counts=calls, original_evaluator_locals=final_locals,
    original_gate_numerical_ledger=ledger,
    original_final_evaluator_called=bool(calls.get('evaluate_registration_transform')),
    point_input_arrays_unchanged=True, all_external_inputs_unchanged=True,
    loaded_production_sources_match_actual_release=loaded,
    original_23_rejected_source_replayed=False, original_failure_unchanged=True,
    diagnostic_current_source_distinct_from_online_rejected=True,
    dense_RGB_proof_executed=False, three_frame_confirmation_executed=False,
    source_age_absolute_limit_sec=1.6,
    registration_alone_within_full_source_age_ceiling=call_elapsed < 1.6,
    live_owner_freshness_or_pipeline_budget_replayed=False,
    branch_stop_on_original_registration_failure=not result.ok,
    next_stage_authorized_or_performed=False,
    limits=['Original ICP is geometry-only; matching pending identity tokens cannot create visual identity.',
        'Reference is an exact recorded source; current is the first preselected diagnostic source, not any original rejected source.',
        'Original registration uses support-yaw plus translation, not unrestricted 6DoF deformation or a fitted curved-object model.',
        'The function has finite iterations but no internal deadline callback; measured diagnostic time is not a live-freshness certificate.',
        'No RGB warp, dense holdout, point-cloud fusion, motion plan or execution was performed.'],
    resources=dict(user_sec=usage.ru_utime, system_sec=usage.ru_stime,
        max_rss_KiB=usage.ru_maxrss, affinity=sorted(os.sched_getaffinity(0)),
        nice=os.getpriority(os.PRIO_PROCESS,0), worker_count=1,
        function_call_profiler_enabled=True),
    total_inprocess_wall_sec=time.monotonic()-started)
path = OUT/'result.json'
path.open('x').write(json.dumps(report,ensure_ascii=False,sort_keys=True,indent=2,default=normal)+'\n')
print(json.dumps(dict(path=str(path),sha256=sha(path.read_bytes()),
    result=report['geometry_result'],registration_elapsed_sec=call_elapsed,
    original_function_call_counts=calls),default=normal))
