"""Run one finite candidate pytest group inside the existing kernel sandbox."""
import argparse
import importlib.util
import os
from pathlib import Path
import sys

ROOT = Path(__file__).resolve().parent
W = ROOT.parents[2]
TESTS = W/'src/alicia_flexible_grasp_supervisor/tests'
GROUPS = {
    'helper': [ROOT/'tests/test_contact_geometry_baseline.py'],
    'consumers': [TESTS/name for name in (
        'test_contact_linear_compensation.py',
        'test_motion_gateway_controller_start.py',
        'test_r22_mapped_episode_independent.py',
        'test_r22_dual_reference_independent.py',
        'test_observation_path_guard.py',
        'test_observation_path_velocity.py',
        'test_contact_tracking_contract.py',
        'test_r28_mapped_dispatch_timing.py')],
}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--group', choices=sorted(GROUPS)+['consumer-one'], required=True)
    parser.add_argument('--test-file', choices=[p.name for p in GROUPS['consumers']])
    parser.add_argument('--collect-only', action='store_true')
    args = parser.parse_args()
    if os.environ.get('INTEGRATED_SANDBOX') != '1':
        raise RuntimeError('use run_isolated; this entry never connects to ROS or devices')
    out = Path(os.environ['SIMULATION_VALIDATION_OUTPUT'])
    if args.group == 'consumer-one':
        if not args.test_file:
            raise ValueError('explicit declared consumer file required')
        files = [p for p in GROUPS['consumers'] if p.name == args.test_file]
    else:
        if args.test_file:
            raise ValueError('single file only applies to consumer-one')
        files = GROUPS[args.group]
    sys.path.insert(0, str(W))
    spec = importlib.util.spec_from_file_location('production_candidate_r1382_plugin', ROOT/'candidate_plugin.py')
    plugin = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(plugin)
    import pytest
    return pytest.main(['-q', '-p', 'no:cacheprovider', '--disable-warnings',
        '--rootdir', str(W),
        '--basetemp', str(out/'pytest_tmp'), '--junitxml', str(out/'junit.xml'),
        *(['--collect-only'] if args.collect_only else []),
        *map(str, files)], plugins=[plugin])


if __name__ == '__main__':
    raise SystemExit(main())
