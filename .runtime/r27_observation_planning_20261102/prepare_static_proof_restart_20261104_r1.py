"""Bind actual local validation to the unchanged native manual restart inputs."""
import argparse
from copy import deepcopy
import hashlib
import importlib.util
import json
import os
from pathlib import Path
import sys
import time

W = Path(__file__).resolve().parents[2]
B = Path('/home/zhuyupei/ssd_data/实验记录/Robot-Controller')
M = B / 'maintenance/r27_observation_planning_20261102'
F = M / 'planar_physical_start_timing_fix_20261104_r1'
R = M / 'physical_static_contract_cache_manual_restart_20261104_r1'
O = M / 'timing_fix_manual_restart_20261103_r1'
sys.path.insert(0, str(W / 'tools'))
from experiment_storage import select


def ref(path):
    return dict(path=str(path), sha256=hashlib.sha256(path.read_bytes()).hexdigest())


def checked(reference):
    p = Path(reference['path'])
    assert ref(p) == reference
    return json.loads(p.read_bytes())


def load(relative, sources):
    path = W / relative
    assert ref(path)['sha256'] == sources[relative]
    spec = importlib.util.spec_from_file_location('_r28_' + path.stem, path)
    module = importlib.util.module_from_spec(spec)
    sys.modules[spec.name] = module
    exec(compile(path.read_bytes(), str(path), 'exec'), module.__dict__)
    return module


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--review', type=Path, required=True)
    parser.add_argument('--review-sha256', required=True)
    args = parser.parse_args()
    assert __debug__ and sys.flags.no_user_site
    review_ref = dict(path=str(args.review.resolve()), sha256=args.review_sha256)
    review = checked(review_ref)
    scope = checked(ref(F / 'target_source_review_r1.json'))
    storage = select('ssd')
    binding = storage.validate(R, expected=scope['storage_binding'])
    previous = checked(dict(path=str(O / 'release.json'),
        sha256='d890be75568b450b352fca5ff46defa3005a994118f642a6f1156399a5ab9ea2'))
    target_ref = ref(B / 'ros_log/integrated_regression/physical_static_contract_cache_target_20261104_r1/result.json')
    target = checked(target_ref)
    assert target['passed'] is True and target['source_unchanged'] is True
    assert target['source_sha256'] == scope['source_sha256']
    assert target['test_files'] == scope['test_selection']
    assert review['passed'] is True and review['actual_targeted_regression'] == target_ref
    assert review['baseline_full_regression'] == previous['baseline_full_regression']
    native = load('tools/full_stack_start.py', target['source_sha256'])
    typed = load('tools/diagnostics/verify_physical_reference_startup.py', target['source_sha256'])
    native.source_check(target['source_sha256'])

    def write(path, value):
        raw = (json.dumps(value, ensure_ascii=False, indent=2) + '\n').encode()
        storage.validate(path, expected=binding)
        with path.open('xb') as stream:
            stream.write(raw)
            stream.flush()
            os.fsync(stream.fileno())
        assert path.read_bytes() == raw
        return ref(path)

    release = dict(schema=1, kind='inherited_full_plus_targeted',
        generation='R28_STATIC_PROOF_CACHE_MANUAL_RESTART_20261104',
        created_ns=time.time_ns(), passed=True, reviewed=True, installed=True,
        installed_meaning='Verified on-disk source only; no current runtime or physical success claim.',
        source_sha256=target['source_sha256'], source_count=len(target['source_sha256']),
        baseline_full_regression=previous['baseline_full_regression'],
        actual_targeted_regression=target_ref, source_delta=review['source_delta'],
        targeted_test_files=target['test_files'], evidence_review=review_ref,
        driver_build=previous['driver_build'], full_regression_passed=False,
        current_full_regression_executed=False, runtime_loaded=False,
        physical_grasp_verified=False, automatic_execution_authorized=False,
        preparation_instruction=ref(R / 'user_restart_instruction.json'),
        storage_binding=binding, github_sync_authorized=False,
        previous_production_release=ref(O / 'release.json'),
        source_snapshot=ref(F / 'source_snapshot_r1/receipt.json'))
    verification = native.release_evidence(release)
    driver_ref, driver = native.driver_build_evidence(release)
    release_ref = write(R / 'release.json', release)
    parent_ref = dict(path=str(O / 'startup_artifacts.json'),
        sha256='8645cc7f34ee880de430015b36e5711e2e463ef1a2b23a4cf706403347681288')
    assets = deepcopy(checked(parent_ref))
    assets.update(current_release=release_ref, recorded_ns=time.time_ns(),
        preparation_instruction=release['preparation_instruction'],
        storage_binding=binding, previous_preparation_assets=parent_ref,
        github_sync_authorized=False)
    # Keep schema6's original typed parent and full-baseline derivation exactly.
    typed.verify_assets(assets)
    assets_ref = write(R / 'startup_artifacts.json', assets)
    result = dict(kind='local_static_proof_release_and_typed_assets_validation',
        passed=True, recorded_ns=time.time_ns(), operator=ref(Path(__file__)),
        release=release_ref, typed_assets=assets_ref, independent_review=review_ref,
        verification=verification, driver_build=driver_ref,
        nodes_started=False, ros_connected=False, motion_commands_sent=False,
        physical_grasp_verified=False, github_written=False, storage_binding=binding)
    output = write(R / 'offline_preparation_result.json', result)
    print(json.dumps(dict(passed=True, result=output, release=release_ref,
        assets=assets_ref, targeted_summary=verification['targeted_summary']), ensure_ascii=False))


if __name__ == '__main__':
    main()
