"""Set the frozen Python environment before loading the original observation worker."""
import argparse
import hashlib
import importlib
import json
import os
from pathlib import Path
import sys
import time
import traceback

STARTED = time.monotonic_ns()
EXPECTED = {'numpy': '1.24.4', 'mujoco': '3.2.3', 'cv2': '4.13.0',
            'torch': '2.4.1+cpu', 'ultralytics': '8.4.80', 'matplotlib': '3.7.5'}


def require(condition, reason):
    if not condition:
        raise RuntimeError(reason)


def sha(path):
    with path.open('rb') as stream:
        digest = hashlib.sha256()
        for block in iter(lambda: stream.read(1024 * 1024), b''):
            digest.update(block)
    return digest.hexdigest()


def load(path):
    return json.loads(path.read_bytes())


def record(path, data):
    with path.open('x', encoding='utf-8') as stream:
        json.dump(data, stream, ensure_ascii=False, allow_nan=False, indent=2)
        stream.write('\n')


def module_origin(module):
    path = getattr(module, '__file__', None)
    actual = Path(path).resolve(strict=True) if path else None
    return {'version': getattr(module, '__version__', None), 'file': str(actual) if actual else None,
            'sha256': sha(actual) if actual else None,
            'search_path': list(getattr(module, '__path__', []))}


def locked(root, ref):
    path = root / ref['path']
    require(root in path.resolve(strict=True).parents and sha(path) == ref['sha256'],
            'BOOTSTRAP_LOCKED_FILE_MISMATCH:' + str(path))
    return path


def execute(policy_path, run_id):
    require(os.environ.get('INTEGRATED_SANDBOX') == '1', 'BOOTSTRAP_REQUIRES_ORIGINAL_ISOLATION')
    output = Path(os.environ['SIMULATION_VALIDATION_OUTPUT']).resolve(strict=True)
    root = policy_path.parent.parent
    require(output.parent == root / 'raw' and output.name.startswith('contact_attempt_'), 'BOOTSTRAP_OUTPUT_OUTSIDE_VERSION')
    worker_dispatched = False
    try:
        preloaded = sorted(key for key in sys.modules if key in EXPECTED or
                           key == 'simulation_validation.a_physics_worker')
        require(not preloaded, 'BOOTSTRAP_PROCESS_ALREADY_HAS_NUMERICAL_OR_WORKER_MODULES:' + str(preloaded))
        policy = load(policy_path)
        require(policy['protocol'] == 'CONTACT_COOBS_01_SAME_PROCESS', 'BOOTSTRAP_WRONG_PROTOCOL')
        config_path = locked(root, policy['vision_config'])
        cfg = load(config_path)
        for name in ('weights', 'numpy_init', 'opencv_init', 'torch_init', 'ultralytics_init'):
            dep = cfg['dependencies'][name]
            require(sha(Path(dep['path'])) == dep['sha256'], 'BOOTSTRAP_FROZEN_DEPENDENCY_CHANGED:' + name)
        # This adapter module has only standard-library imports before runtime setup.
        from simulation_validation import observation_pilot_vision as vision
        require('numpy' not in sys.modules, 'BOOTSTRAP_ADAPTER_IMPORTED_NUMPY_TOO_EARLY')
        vision.prepare_vision_runtime(config_path)
        vision.use_local_caches(output)
        imports_started = time.monotonic_ns()
        imported = {name: importlib.import_module(name) for name in EXPECTED}
        matplotlib_toolkit = importlib.import_module('mpl_toolkits')
        toolkit_3d = importlib.import_module('mpl_toolkits.mplot3d')
        from ultralytics import YOLO
        require(all(module.__version__ == EXPECTED[name] for name, module in imported.items()),
                'BOOTSTRAP_VERSION_MISMATCH')
        origins = {name: module_origin(module) for name, module in imported.items()}
        origins.update(mpl_toolkits=module_origin(matplotlib_toolkit), mplot3d=module_origin(toolkit_3d))
        user_site = Path(cfg['python_user_site']).resolve()
        require(all(user_site in Path(origins[n]['file']).parents for n in
                    ('numpy', 'cv2', 'torch', 'ultralytics', 'matplotlib', 'mplot3d')),
                'BOOTSTRAP_MIXED_USER_AND_SYSTEM_PACKAGE_ORIGINS')
        expected_origin = {'numpy': 'numpy_init', 'cv2': 'opencv_init', 'torch': 'torch_init',
                           'ultralytics': 'ultralytics_init'}
        require(all(origins[n]['file'] == cfg['dependencies'][k]['path']
                    and origins[n]['sha256'] == cfg['dependencies'][k]['sha256']
                    for n, k in expected_origin.items()), 'BOOTSTRAP_PACKAGE_DIGEST_MISMATCH')
        require(Path(cfg['mujoco_path']).resolve() in Path(origins['mujoco']['file']).parents,
                'BOOTSTRAP_MUJOCO_ORIGIN_MISMATCH')
        require('simulation_validation.a_physics_worker' not in sys.modules,
                'BOOTSTRAP_WORKER_IMPORTED_BEFORE_ENVIRONMENT')
        imports_finished = time.monotonic_ns()
        from simulation_validation import a_physics_worker
        ready = time.monotonic_ns()
        require(imported['numpy'] is sys.modules['numpy'], 'BOOTSTRAP_NUMPY_CHANGED_BY_WORKER_IMPORT')
        record(output / 'combined_bootstrap.json', dict(
            status='COMBINED_PROCESS_BOOTSTRAP_PASS', run_id=run_id, pid=os.getpid(),
            started_monotonic_ns=STARTED, ready_monotonic_ns=ready,
            numerical_import_started_ns=imports_started, numerical_import_finished_ns=imports_finished,
            python_executable=sys.executable, python_version=sys.version,
            numpy_present_at_entry=False, original_worker_imported_after_runtime_setup=True,
            sys_path=sys.path, vision_config_sha256=policy['vision_config']['sha256'],
            frozen_weights=dict(cfg['dependencies']['weights']), module_origins=origins,
            numeric_environment='shared pinned NumPy instance, verified again against original load_engine in worker',
            expected_versions=EXPECTED, yolo_class=YOLO.__module__ + '.' + YOLO.__name__,
            cache_locations={k: os.environ[k] for k in ('YOLO_CONFIG_DIR', 'TORCH_HOME', 'MPLCONFIGDIR', 'XDG_CACHE_HOME')},
            hardware_access=False))
        os.environ['OBS_PILOT02_BOOTSTRAP_PID'] = str(os.getpid())
        sys.argv = [str(Path(a_physics_worker.__file__)), '--research-contact-coobs', str(policy_path),
                    '--observation-run-id', run_id]
        worker_dispatched = True
        return a_physics_worker.main()
    except BaseException as exc:
        failure = dict(status='COMBINED_PROCESS_EXCEPTION', run_id=run_id, pid=os.getpid(),
                       worker_dispatched=worker_dispatched,
                       error_type=type(exc).__name__, error=str(exc), traceback=traceback.format_exc())
        if not worker_dispatched:
            failure.update(new_mj_steps=0, ctrl_write_calls=0)
        record(output / 'bootstrap_or_worker_exception.json', failure)
        traceback.print_exc()
        return 1


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--policy', required=True, type=Path)
    parser.add_argument('--run-id', required=True)
    args = parser.parse_args()
    return execute(args.policy.resolve(strict=True), args.run_id)


if __name__ == '__main__':
    raise SystemExit(main())
