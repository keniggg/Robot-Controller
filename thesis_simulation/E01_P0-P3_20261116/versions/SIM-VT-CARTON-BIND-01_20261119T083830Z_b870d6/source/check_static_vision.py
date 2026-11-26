"""Test the frozen detector on the single actual step-zero RGB-D exposure."""
import argparse
import hashlib
import importlib.util
import json
import os
from pathlib import Path
import sys
import time


def sha(path):
    with Path(path).open('rb') as stream:
        return hashlib.sha256(stream.read()).hexdigest()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--release', type=Path, required=True)
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    release = args.release.resolve(strict=True)
    output = args.output.resolve()
    output.mkdir()
    for key, subdir in (('YOLO_CONFIG_DIR', 'yolo'), ('XDG_CACHE_HOME', 'cache'),
                        ('MPLCONFIGDIR', 'mpl'), ('TORCH_HOME', 'torch')):
        directory = output / subdir
        directory.mkdir()
        os.environ[key] = str(directory)
    os.environ['YOLO_OFFLINE'] = 'true'
    os.chdir(output)

    from numpy import isfinite, load, save
    versions = release.parent
    coobs = versions / 'SIM-E03-B-VT-01-COOBS_20261119T034834Z_13c301'
    frozen = json.loads((coobs/'configs/screen_contact_frozen.json').read_text())['perception']
    caller = Path(frozen['path'])
    if sha(caller) != frozen['sha256']:
        raise ValueError('Frozen detector adapter SHA256 mismatch')
    module_spec = importlib.util.spec_from_file_location('carton_frozen_detector', caller)
    module = importlib.util.module_from_spec(module_spec)
    sys.modules[module_spec.name] = module
    module_spec.loader.exec_module(module)

    worker = release / 'models/worker_preflight_03'
    index = worker/'rgbd/frames.jsonl'
    rows = index.read_text().splitlines()
    if len(rows) != 1:
        raise ValueError('expected exactly one step-zero preflight exposure')
    row = json.loads(rows[0])
    if row['physical_step'] != 0 or not row['sensor_accepted_for_algorithm']:
        raise ValueError('exposure is outside the original optical admission scope')
    rgb, depth_path = (worker/row[key] for key in ('rgb_lossless_path', 'depth_axial_m_path'))
    depth = load(depth_path, allow_pickle=False)
    detector = module.FrozenDetector(release)
    start = time.perf_counter_ns()
    pred, mask = detector.predict(rgb, depth.shape)
    elapsed = time.perf_counter_ns()-start

    mask_file = None
    if mask is not None:
        mask_file = output/'prediction_mask.npy'
        save(mask_file,mask,allow_pickle=False)
    valid = isfinite(depth) & (depth > 0) & (depth < 2.)
    result = dict(schema=1, scope='actual zero-step optical preflight exposure; offline startup diagnostic only',
                  scene_model_sha256=row['model_sha256'], run_id=row['run_id'], frame_index=row['frame_index'],
                  physical_step=0, capture_monotonic_ns=row['capture_monotonic_ns'],
                  detector_method=frozen, rgb_sha256=sha(rgb), axial_depth_sha256=sha(depth_path), index_sha256=sha(index),
                  raw_valid_depth_ratio=float(valid.mean()),
                  detector_runtime=detector.provenance, calls=1, frozen_result_counts=detector.result_counts,
                  frozen_wrapper_accepted=pred is not None, result=pred,
                  prediction_mask_sha256=sha(mask_file) if mask_file else None,
                  prediction_depth_fraction=float(valid[mask].mean()) if mask is not None else None,
                  detector_elapsed_wall_ns=elapsed, offline_target_iou=None,
                  temporal_tracking_started=False, q1_series_started=False,
                  actual_online_delivery_measured=False, independent_blind_source=False)
    module.write_json(output/'static_vision.json',result)
    print(json.dumps({k:result[k] for k in ('frozen_wrapper_accepted','frozen_result_counts','detector_elapsed_wall_ns')}))


if __name__ == '__main__':
    main()
