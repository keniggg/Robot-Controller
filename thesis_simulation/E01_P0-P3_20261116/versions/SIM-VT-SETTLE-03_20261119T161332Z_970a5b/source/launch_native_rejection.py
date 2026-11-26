"""Bind and launch one original native request in the existing SSD isolation."""
import argparse
import hashlib
import json
import os
from pathlib import Path
import subprocess
import sys


ROOT = Path(__file__).resolve().parents[1]
WORKTREE = ROOT/'source/worktree'
FIXTURE = ROOT.parent/'SIM-VT-FIXTURE-02_20261119T095348Z_f41a80'
EXPECTED_RUN = 'SIM-VT-SETTLE-03_20261119T161332Z_970a5b'
PARENT_MANIFEST = ROOT/'audit/execution_source_manifest_v2.json'


def read(p):
    return json.loads(p.read_bytes())


def digest(p):
    return hashlib.sha256(p.read_bytes()).hexdigest()


def add(mapping, p):
    resolved = p.resolve(strict=True)
    hashed = digest(resolved)
    if str(resolved) in mapping and mapping[str(resolved)] != hashed:
        raise ValueError('Existing source identity differs: '+str(resolved))
    mapping[str(resolved)] = hashed


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--plan', action='store_true', help='report the pre-bound isolated command only')
    args = p.parse_args()
    if ROOT.name != EXPECTED_RUN:
        raise ValueError('This launcher is tied to one recovered SSD version')
    child = ROOT/'source/check_measured_native_rejection.py'
    restore = ROOT/'characterization/restore/post_settle_revalidation.json'
    restored_iso = restore.parent/'isolation_result.json'
    r = read(restore)
    if r['status'] != 'POST_SETTLE_REVALIDATION_PASS' or not read(restored_iso)['passed']:
        raise ValueError('A true fulfilled independent restore and isolation record is required')
    if not r['native_projection']['right_finger_m'] > .025:
        raise ValueError('Exact native rejection probe is scoped to the measured over-limit endpoint')
    fixture = FIXTURE/'configs/fixed_fixture_contract.json'
    build = FIXTURE/'source/native_build/results.json'
    cmd = read(FIXTURE/'plans/native_stationary/command.json')['command']
    params = Path(cmd[cmd.index('--parameters')+1])
    if str(params) != '/home/zhuyupei/ssd_data/实验记录/Robot-Controller/maintenance/simulation_supplement_completion_20261109T041430Z/simulation_speed_parameters_r1192/derived_parameters.json':
        raise ValueError('Frozen native-use parameter record changed')
    source_manifest = read(PARENT_MANIFEST)
    canonical = source_manifest['canonical_source_sha256']
    for path in (Path(__file__), child, restore, restored_iso, Path(r['snapshot']['path']),
                 fixture, Path(read(fixture)['scene']['path']), Path(read(fixture)['model']['path']),
                 build, params):
        add(canonical,path)
    b = read(build)
    for key in ('source','binary','native_parameters','vendor_sources','original_parameter_header',
                'generated_parameter_header','generated_kdl_source','transport_seed_patch','fixture_header'):
        path = Path(b[key]['path'])
        if digest(path) != b[key]['sha256']:
            raise ValueError('Frozen native dependency changed: '+str(path))
        add(canonical,path)
    manifest = ROOT/'audit/native_rejection_source_manifest.json'
    if manifest.exists():
        if read(manifest) != source_manifest:
            raise ValueError('Frozen native probe manifest differs')
    elif args.plan:
        print('Native probe sources checked; invocation will first write a new frozen manifest at:',manifest)
        return 0
    else:
        with manifest.open('x',encoding='utf-8') as f:
            json.dump(source_manifest,f,ensure_ascii=False,indent=2)
            f.write('\n')
    output = ROOT/'runs/native_rejection'
    cpus = ','.join(map(str, read(ROOT/'configs/frozen_budget.json')['cpu_affinity']))
    command = [sys.executable, '-B', '-m', 'simulation_validation.isolation', 'plan' if args.plan else 'run',
               '--output', str(output), '--source-manifest', str(manifest), '--storage-backend','ssd',
               '--cpus',cpus,'--timeout-sec','120','--',str(child),'--restore',str(restore),
               '--restore-isolation',str(restored_iso),'--fixture-contract',str(fixture),
               '--build',str(build),'--parameters',str(params)]
    rc = subprocess.run(command,cwd=WORKTREE,env={**os.environ,'PYTHONDONTWRITEBYTECODE':'1'}).returncode
    if rc or args.plan:
        return rc
    isolated = read(output/'isolation_result.json')
    probed = read(output/'native_measured_state_rejection.json')
    return 0 if (isolated['passed'] and probed['raw_native_rejection_verified'] and probed['native_requests']==1) else 1


if __name__=='__main__':
    sys.exit(main())
