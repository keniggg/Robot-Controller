"""Generate a byte-bound observation-interface configuration from archived sources."""
import argparse
import hashlib
import json
from pathlib import Path


def ref(p, expected=None):
    p = p.resolve(strict=True)
    digest = hashlib.sha256(p.read_bytes()).hexdigest()
    if expected is not None and digest != expected:
        raise ValueError(f'frozen source changed: {p}')
    return dict(path=str(p), sha256=digest)


def load(p):
    return json.loads(p.read_bytes())


def make(root):
    track = root / 'SIM-VT-TRACK-01_20261119T072254Z_4f4936'
    quality = root / 'SIM-VT-QUALITY-02_20261119T075330Z_005cda'
    e02 = root / 'SIM-E02-B_20261118T082354Z_1ba6ab'
    hand = root / 'SIM-VT-CONTROL-HANDOFF-01_20261120T042421Z_0b18bf'
    source_roi = root / 'SIM-E03-B-VT-01-ROI_20261119T040556Z_12de62' / 'configs/frozen_frame_and_roi_plan.json'
    roi = load(source_roi)
    detector = roi['frozen_detector']
    reused = root / 'SIM-REUSE-01_20261119T012026Z_3b8ebc' / 'source_snapshot/.worktrees/protocol-v3-upgrade'
    user_site = Path('/home/zhuyupei/.local/lib/python3.8/site-packages')
    files = {
        'archived_detector_registry': ref(source_roi),
        'detector_code': ref(Path(roi['frozen_perception_code']['path']), roi['frozen_perception_code']['sha256']),
        'detector_wrapper': ref(Path(detector['wrapper_path']), detector['wrapper_sha256']),
        'weights': ref(Path(detector['weight_path']), detector['weight_sha256']),
        'renderer': ref(e02 / 'scripts/render_scene_b.py'),
        'acquisition_policy_source': ref(e02 / 'scripts/physics_fov_checked.py'),
        'detector_scheduler_source': ref(e02 / 'scripts/vision_e02b.py'),
        'tracker': ref(track / 'scripts/tracking_algorithms.py'),
        'tracker_config': ref(track / 'configs/tracking_frozen.json'),
        'quality': ref(quality / 'scripts/quality_gate.py'),
        'quality_config': ref(quality / 'configs/quality_protocol.json'),
        'handoff_renderer': ref(hand / 'source/render_hold_snapshots_v3.py'),
        'handoff_screenshots': ref(hand / 'screenshots/manifest.json'),
        'numpy_init': ref(user_site / 'numpy/__init__.py'),
        'opencv_init': ref(user_site / 'cv2/__init__.py'),
        'torch_init': ref(user_site / 'torch/__init__.py'),
        'ultralytics_init': ref(user_site / 'ultralytics/__init__.py'),
    }
    return {
        'schema': 1,
        'scope': 'single known-scene observation development pilot, software-only measured delivery',
        'dependencies': files,
        'detector_provenance': {k: detector[k] for k in ('parameters','torch_version','ultralytics_version','opencv_version','class_map')},
        'python_user_site': str(user_site),
        'mujoco_path': str(reused / '.runtime/mujoco-3.2.3'),
        'opengl_path': str(reused / 'simulation_validation/vendor/pyopengl_3_1_7'),
        'mujoco_version': '3.2.3',
        'model_sha256': ref(hand / 'models/frozen_scene/model.xml')['sha256'],
        'physics_step_us': 2000,
        'camera_fps': 15,
        'detection_stride_regular_frames': 3,
        'capture_times_rounding': 'first source boundary at or after each regular 1/15 second interval with local origin 0',
        'camera_name': 'unknown_rgbd',
        'resolution_wh': [653, 489],
        'render_group_ids': {'carton_side_geom': 4, 'carton_top_skin': 3, 'pure_collision_hidden': 5},
        'sensor_to_estimator_interface': 'same-process FIFO of timestamped sensor-only packages',
        'tracking_period': 'once per causally received unique RGB-D frame, qualified YOLO reseed only',
        'tactile_interface': 'NOT_CONNECTED; no synthetic samples injected',
        'delivery_policy': 'LOCKSTEP: physics waits for render, inference and consumer; simulated age is not wall latency',
        'watchdog': 'original parent process wall timeout remains in force',
    }


if __name__ == '__main__':
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('versions', type=Path)
    p.add_argument('out', type=Path)
    a = p.parse_args()
    with a.out.open('x', encoding='utf-8') as f:
        json.dump(make(a.versions),f,ensure_ascii=False,indent=2)
        f.write('\n')
