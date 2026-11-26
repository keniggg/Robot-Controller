"""One finite paired native planning diagnostic with unchanged algorithms."""
import concurrent.futures
import copy
import json
import os
from pathlib import Path
import sys
import time

W = Path('/home/zhuyupei/alicia_wa_full/.worktrees/protocol-v3-upgrade')
sys.path.insert(0, str(W))
from simulation_validation.evidence import checked_path, reference, write_new
from simulation_validation.isolation import _storage, run_isolated

C = Path('/home/zhuyupei/ssd_data/实验记录/Robot-Controller/maintenance/simulation_supplement_completion_20261109T041430Z')
S = C.parent/'simulation_validation_20261104_r1'
out = C/'production_fk_handoff_probe_r1381'
child = W/'.runtime/simulation_resume_r1017/fk_handoff_probe_child_r1381.py'
source_manifest = C/'source_manifest_r1341.json'
endpoint = S/'observation_clock_capture_r2/observation_result.json'
assert reference(endpoint)['sha256'] == '8befdb99c8a5f7edb50bb122153118c576ae246495119f5ff15a2119214d4135'
assert not json.loads((C/'checkpoint/PAUSED.json').read_bytes())['user_paused']
inputs = json.loads(endpoint.read_bytes())
parameters = checked_path(inputs['input_binding']['configuration'])
assert reference(parameters)['sha256'] == '31ce0425fdd8d76d6bddab7f20f96349161538ebdb24bd119ead17c35d4623e6'
build = C.parent/'simulation_cuda_campaign_20261107T093118Z/native_build_r217/results.json'
previous = json.loads(source_manifest.read_bytes())
for path, digest in previous['canonical_source_sha256'].items():
    assert reference(path)['sha256'] == digest, path
storage, binding = _storage(out, 'ssd')
out.mkdir()
manifest = copy.deepcopy(previous)
manifest['canonical_source_sha256'][str(child)] = reference(child)['sha256']
manifest['retained_runtime_source_bindings'][str(child)] = reference(child)['sha256']
manifest_path = out/'source_manifest.json'
write_new(manifest_path, manifest)
params = json.loads(parameters.read_bytes())['parameters']
criteria = dict(schema=1, created_utc_ns=time.time_ns(),
    user_intent='用仿真快速打通真机源代码问题；先同输入复现和受控验证，不启动真机',
    previous_source_manifest=reference(source_manifest), source_manifest=reference(manifest_path),
    endpoint_replay=reference(endpoint), parameters=reference(parameters), native_build=reference(build),
    child=reference(child), host=reference(__file__),
    modes=['pose', 'joint'], maximum_planning_entries=2, automatic_retry=False,
    declared_new_seed=20261112, seed_is_historical=False,
    planning_time_sec=params['/robot/observation_pose_planning_time'], ik_timeout_sec=.2,
    velocity_scaling=params['/robot/unknown_observation_timing/velocity_scaling'],
    acceleration_scaling=params['/robot/unknown_observation_timing/acceleration_scaling'],
    scene_scope='original hash-bound URDF/SRDF/FCL self collision and joint limits, no reconstructed external obstacles; historical full PlanningScene was not recorded',
    full_historical_scene_reproduction=False, endpoint_original_checks_reexecuted=False,
    endpoint_proof_inherited=reference(endpoint), dense_path_checks_unchanged=True,
    required_negative_controls=['real FCL blocking box rejected', 'original joint limit rejected'],
    decision_rule='describe whether target representation changes this native component outcome; never infer production bug, full strict-path feasibility or safe motion from this component alone',
    maximum_parallel_workers=2, cpu_affinity=sorted(os.sched_getaffinity(0)),
    observed_load_average=os.getloadavg(), cpu_sets={'pose':[4,5], 'joint':[6,7]},
    isolated_wall_watchdog_sec=90., hardware_connected=False, physical_steps=0,
    execution_calls=0, production_source_modified=False, storage_binding=binding)
write_new(out/'criteria.json', criteria)

def run(mode):
    result = run_isolated(out/mode, manifest_path,
        [str(child), '--criteria', str(out/'criteria.json'), '--mode', mode],
        cpus=criteria['cpu_sets'][mode], timeout_sec=90)
    return mode, result

with concurrent.futures.ThreadPoolExecutor(max_workers=2) as pool:
    rows = list(pool.map(run, criteria['modes']))
results = []
for mode, isolation in rows:
    f = out/mode/'results.json'
    result = json.loads(f.read_bytes()) if f.exists() else None
    results.append(dict(mode=mode, isolation=isolation,
        result=reference(f) if f.exists() else None,
        measurement_complete=result.get('measurement_complete') if result else False,
        error=result.get('error') if result else 'no child result',
        plan_solved=(result.get('plan') or {}).get('solved') if result else None,
        plan_wall_sec=(result.get('plan') or {}).get('wall_sec') if result else None))
summary = dict(schema=1, criteria=reference(out/'criteria.json'), results=results,
    comparison_complete=all(x['measurement_complete'] and x['isolation']['passed'] for x in results),
    production_defect_proven=False, production_patch_implemented=False,
    full_path_or_hardware_success_inferred=False, source_algorithms_changed=False,
    physical_steps=0, execution_calls=0)
write_new(out/'results.json', summary)
storage.validate(out, expected=binding)
print(json.dumps(summary, ensure_ascii=False), flush=True)
