"""One offline source-face-model counterfactual; never a production receipt."""
from pathlib import Path
import hashlib
import importlib.util
import json
import os
import resource
import sys
import time
import traceback

import numpy as np

W = Path('/home/zhuyupei/alicia_wa_full/.worktrees/protocol-v3-upgrade')
D = Path('/home/zhuyupei/ssd_data/实验记录/Robot-Controller/maintenance/r27_observation_planning_20261102/measurement_identity_replay_20261104_r1')
OUT = D/'source_face_model_counterfactual_r1'
from alicia_grasp_modes.tabletop import Config
from alicia_grasp_modes.rgb_observation_handoff import _mask
from alicia_grasp_modes.arrival_dense_identity import freeze_reference
from alicia_flexible_grasp.vision.rgbd_rectification import rectification_rgb_valid_mask


def sha(raw):
    return hashlib.sha256(raw).hexdigest()


def arrsha(value):
    return sha(np.ascontiguousarray(value).tobytes())


def read(name):
    return json.loads((D/name).read_bytes())


def normal(value):
    if isinstance(value, np.ndarray):
        return value.tolist()
    if isinstance(value, np.generic):
        return value.item()
    raise TypeError(type(value).__name__)


started_total = time.monotonic()
manifest = json.loads((OUT/'candidate_manifest.json').read_bytes())
candidate_path = Path(manifest['candidate']['path'])
assert sha(candidate_path.read_bytes()) == manifest['candidate']['sha256']
assert sha(Path(manifest['original']['path']).read_bytes()) == manifest['original']['sha256']
spec = importlib.util.spec_from_file_location('alicia_grasp_modes._source_face_counterfactual', candidate_path)
candidate = importlib.util.module_from_spec(spec)
sys.modules[spec.name] = candidate
spec.loader.exec_module(candidate)

assert sha((D/'reference_replay_result.json').read_bytes()) == '811330fc09ba6e2e23b17beb75621f51af69148dfb7a5ff76225a975c8e53ff0'
assert sha((D/'diagnostic_arrival_replay_result.json').read_bytes()) == '86c249ca79c9a36b5549f60c68037bedac49d00f2e03b38663fffc45c0f9da76'
reference = read('reference_replay_result.json')
diagnostic = read('diagnostic_arrival_replay_result.json')
assert reference['config'] == diagnostic['config']
config = Config(**reference['config'])
camera_rows = read('camera_parameters_brackets.json')
camera_reference = camera_rows[0]['before']['payload']['parameters']
camera_current = camera_rows[2]['before']['payload']['parameters']
for index in (0, 2):
    a, b = (camera_rows[index][key]['payload']['parameters'] for key in ('before', 'after'))
    for key in ('fx', 'fy', 'cx', 'cy', 'width', 'height', 'depth_scale', 'align_depth_to_color'):
        assert a[key] == b[key]
    assert a['runtime_profile']['rectification'] == b['runtime_profile']['rectification']

rgb = np.load(D/'reference_exact/color.npy', allow_pickle=False)
raw = np.load(D/'reference_exact/depth.npy', allow_pickle=False)
mask = _mask(np.load(D/'reference_exact/mask.npy', allow_pickle=False), rgb.shape[:2])
valid = rectification_rgb_valid_mask(camera_reference, rgb.shape[:2])
assert arrsha(rgb) == reference['rgb_sha256']
assert arrsha(raw) == reference['raw_depth_sha256']
assert arrsha(mask) == reference['normalized_mask_sha256']
assert arrsha(valid) == reference['rgb_valid_mask_sha256']
assert freeze_reference(rgb, mask, valid, reference['source_stamp_ns']).digest == reference['online_reference_digest']

role = 'arrival_diagnostic_nearby_NOT_REJECTED_SOURCE'
current_rgb = np.load(D/role/'color.npy', allow_pickle=False)
current_raw = np.load(D/role/'depth.npy', allow_pickle=False)
current_mask = _mask(np.load(D/role/'replayed_candidate_mask.npy', allow_pickle=False), current_rgb.shape[:2])
current_valid = rectification_rgb_valid_mask(camera_current, current_rgb.shape[:2])
assert arrsha(current_rgb) == diagnostic['rgb_sha256']
assert arrsha(current_raw) == diagnostic['raw_depth_sha256']
assert arrsha(current_valid) == diagnostic['valid_mask_sha256']
assert arrsha(current_mask) == diagnostic['stages']['arrival_refinement']['normalized_01_mask_sha256']
assert diagnostic['source_stamp_ns'] == 1793755837212637662
assert diagnostic['original_rejected_frame_replay'] is False
arrays = (rgb, raw, mask, valid, current_rgb, current_raw, current_mask, current_valid)
before = [arrsha(value) for value in arrays]


def check_inputs():
    assert [arrsha(value) for value in arrays] == before


source = candidate.FrozenMeasuredFaceSource(raw, '16UC1', camera_reference['depth_scale'],
    [camera_reference[k] for k in ('fx', 'fy', 'cx', 'cy')], reference['base_from_camera'],
    reference['support_plane'], config, reference['source_stamp_ns'], reference['source_id'],
    arrsha(rgb), arrsha(mask))
assert source.binding_sha256 == reference['source_binding_sha256']
frame = dict(depth=current_raw.astype(np.float32)*np.float32(camera_current['depth_scale']),
    intrinsics=[camera_current[k] for k in ('fx', 'fy', 'cx', 'cy')],
    transform=np.asarray(diagnostic['base_from_camera']), plane=np.asarray(reference['support_plane']), config=config)

result = dict(schema=1, kind='offline_single_variable_counterfactual_NOT_DEPLOYABLE',
    production_modified=False, historical_failure_preserved=True, live_owner_or_freshness_replayed=False,
    exact_recorded_reference=True, reference_source_stamp_ns=reference['source_stamp_ns'],
    diagnostic_current_source_stamp_ns=diagnostic['source_stamp_ns'],
    actual_rejected_source_replay=False, current_scope=role,
    not_a_three_frame_confirmation=True, not_runtime_readiness=True, not_physical_grasp_success=True,
    manifest=manifest, input_array_sha256=before, source_binding_sha256=source.binding_sha256,
    original_reference_failure=reference['failure'], stages={}, function_calls=[], exception_trace=[])


def trace(frame_obj, event, arg):
    name = frame_obj.f_code.co_name
    if name not in ('extract_measured_face', 'freeze_measured_face', 'corroborate_measured_face',
                    '_affine_proposal', 'refine_train_only_proposal', 'evaluate_appearance'):
        return None
    if event == 'call':
        result['function_calls'].append(dict(name=name, file=frame_obj.f_code.co_filename))
    if event == 'exception':
        values = frame_obj.f_locals
        row = dict(name=name, line=frame_obj.f_lineno, exception_type=arg[0].__name__, reason=str(arg[1]))
        for key in ('angle', 'separation', 'minimum', 'count', 'centre', 'normal'):
            if key in values:
                row[key] = values[key]
        if name == 'corroborate_measured_face' and 'audit' in values:
            row['current_face_extraction_audit'] = values['audit']
            frozen = values['frozen']
            row['reference_measured_point_count'] = len(frozen.points)
            row['current_measured_point_count'] = len(values['points'])
            row['reference_normal'] = frozen.normal
            row['reference_centre'] = frozen.centre
            row['full_current_points_to_reference_plane_max_m'] = float(np.max(np.abs((values['points']-frozen.centre)@frozen.normal)))
            row['full_reference_points_to_current_plane_max_m'] = float(np.max(np.abs((frozen.points-values['centre'])@values['normal'])))
        result['exception_trace'].append(row)
    return trace


sys.settrace(trace)
face = None
start = time.monotonic()
try:
    face = candidate.freeze_measured_face(source, rgb, mask, valid, check_current=check_inputs,
        deadline_monotonic=start+reference['offline_replay_budget_sec'])
    result['stages']['reference_freeze'] = dict(passed=True, elapsed_sec=time.monotonic()-start,
        face_audit=json.loads(face.audit_json), reference_texture_cells=len(face.reference.texture_cells),
        affine_keypoints=len(face.affine_reference.points), training_reference_available=face.training_reference is not None)
except Exception as exc:
    result['stages']['reference_freeze'] = dict(passed=False, elapsed_sec=time.monotonic()-start,
        reason=str(exc), type=type(exc).__name__, traceback=traceback.format_exc())

if face is not None:
    start = time.monotonic()
    deadline = start+1.6
    def current_check():
        check_inputs()
        if time.monotonic() >= deadline:
            raise ValueError('offline_diagnostic_original_frame_budget_exceeded')
    try:
        evidence, audit = candidate.corroborate_measured_face(face, current_rgb, current_mask, current_valid,
            frame, source_ns=diagnostic['source_stamp_ns'], deadline_monotonic=deadline, check=current_check)
        result['stages']['common_face_corroboration'] = dict(passed=evidence.appearance_match,
            code=evidence.code, metrics=evidence.metrics, audit=audit, elapsed_sec=time.monotonic()-start)
    except Exception as exc:
        result['stages']['common_face_corroboration'] = dict(passed=False, elapsed_sec=time.monotonic()-start,
            reason=str(exc), type=type(exc).__name__, traceback=traceback.format_exc())
else:
    result['stages']['common_face_corroboration'] = dict(passed=False, not_run='reference face unavailable')
sys.settrace(None)
check_inputs()
result['input_bytes_unchanged'] = True
result['loaded_ros_modules'] = [name for name in sys.modules if name.split('.')[0] in ('rospy', 'rosbag', 'rosgraph', 'rospkg')]
assert not result['loaded_ros_modules']
release = json.loads(Path(reference['release']['path']).read_bytes())
assert sha(Path(reference['release']['path']).read_bytes()) == reference['release']['sha256']
loaded = {}
for module in list(sys.modules.values()):
    path = getattr(module, '__file__', None)
    if not path:
        continue
    path = Path(path).resolve()
    try:
        relative = str(path.relative_to(W))
    except ValueError:
        continue
    if path.suffix != '.py' or path in (Path(__file__).resolve(), candidate_path):
        continue
    digest = sha(path.read_bytes())
    assert release['source_sha256'].get(relative) == digest, relative
    loaded[relative] = digest
result['loaded_production_sources_match_release'] = loaded
result['production_source_unchanged'] = sha(Path(manifest['original']['path']).read_bytes()) == manifest['original']['sha256']
result['total_inprocess_wall_sec'] = time.monotonic()-started_total
usage = resource.getrusage(resource.RUSAGE_SELF)
result['process_resources'] = dict(user_sec=usage.ru_utime, system_sec=usage.ru_stime,
    max_rss_kib=usage.ru_maxrss, affinity=sorted(os.sched_getaffinity(0)), nice=os.getpriority(os.PRIO_PROCESS, 0))
out = OUT/'result.json'
out.open('x').write(json.dumps(result, ensure_ascii=False, sort_keys=True, indent=2, default=normal)+'\n')
print(json.dumps(dict(path=str(out), sha256=sha(out.read_bytes()), stages=result['stages'],
    total_inprocess_wall_sec=result['total_inprocess_wall_sec']), default=normal))
