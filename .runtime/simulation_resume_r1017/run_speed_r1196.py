"""One bounded 2x R1156 physical component; root alone executes this entry."""
import json
import math
from pathlib import Path
import sys
import time
import uuid

W = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(W))
from simulation_validation.batch import resources
from simulation_validation.evidence import checked_path, reference, write_new
from simulation_validation.isolation import _storage, run_isolated
from simulation_validation.simulation_parameter_record import historical_contract_record


def require(condition, reason):
    if not condition:
        raise ValueError(reason)


def main():
    campaign = Path(Path('/tmp/simulation_current_campaign_path').read_text().strip())
    original = campaign/'link_r1154/experiments/gpu_render_task_r1156/physics'
    output = campaign/'main_motion_speed_r1196'
    manifest = campaign/'source_manifest_r1193.json'
    prep = campaign/'main_motion_prepare_r1195/prepared/prepared.json'
    preparation_path = campaign/'main_motion_prepare_r1195/results.json'
    checks_path = campaign/'simulation_speed_checks_r1193/results.json'
    qualification_path = campaign/'simulation_speed_requalification_r1194/results.json'
    parameter_path = campaign/'simulation_speed_parameters_r1192/derived_parameters.json'
    plan_path = campaign/'simulation_speed_plan_r1192/criteria.json'
    preparation = json.loads(preparation_path.read_bytes())
    qualification = json.loads(qualification_path.read_bytes())
    require(preparation['prepared'] is True and preparation['record'] == reference(prep),
            'exact new component preparation did not pass')
    require(json.loads(checks_path.read_bytes())['all_passed'] is True,
            'new source-bound component checks did not pass')
    require(qualification['accepted'] is True
            and qualification['source_manifest'] == reference(manifest)
            and qualification['parameter_record'] == reference(parameter_path),
            'new 2x/source qualification did not pass')
    historical_contract_record(reference(parameter_path), allow_measured_policy_derivation=True)
    record = json.loads(parameter_path.read_bytes())
    require(record['simulation_derivation']['policy'] == 'arm_main_speed_2x_v1'
            and record['simulation_derivation']['plan'] == reference(plan_path),
            'exact new 2x parameter plan required')
    oldargs = json.loads((original/'command.json').read_bytes())['command']
    cfg = json.loads((original/'configuration_criteria.json').read_bytes())
    data = json.loads(checked_path(preparation['record']).read_bytes())
    require(data['parameter_record'] == reference(parameter_path)
            and data['baseline'] == reference(original/'round_00/results.json')
            and data['source_queries'] == reference(original/'production_graph/native_moveit/queries.jsonl')
            and data['source_query_sequence'] == 4440 and data['source_round_step'] == 55954,
            'prepared component differs from R1156 state/path or new 2x parameters')
    horizon = data['required_sim_sec']
    require(type(horizon) in (int, float) and math.isfinite(horizon) and 0 < horizon <= 120
            and data['max_wall_sec'] == 120., 'original 120s component budgets exceeded')
    argv = ['-m', 'simulation_validation.a_physics_worker',
        '--static-scene', oldargs[oldargs.index('--static-scene')+1],
        '--static-zip', oldargs[oldargs.index('--static-zip')+1],
        '--run-id', 'mujoco-'+uuid.uuid4().hex, '--rounds', '1',
        '--round-sim-sec', str(horizon), '--max-wall-sec', '120',
        '--profile', 'mimic_adjacent_implicit', '--opening-m', '.05',
        '--qualify-stability', '--headless', '--mimic-solver-contrast',
        '--feedback-model', 'sdk_encoder', '--main-motion-speed-component', str(prep)]
    for flag, name in [('--world-object', 'world_object'),
                       ('--nominal-camera-registration', 'nominal_camera_registration'),
                       ('--measured-camera-configuration', 'measured_camera_configuration')]:
        argv += [flag, str(checked_path(cfg[name]))]
    storage, binding = _storage(output, 'ssd')
    output.mkdir()
    current_resources = resources()
    require(current_resources['memory']['MemAvailable'] > 6*1024**3,
            'insufficient component memory')
    write_new(output/'criteria.json', dict(plan=reference(plan_path), preparation=reference(prep),
        preparation_result=reference(preparation_path), source_manifest=reference(manifest),
        checks=reference(checks_path), qualification=reference(qualification_path),
        parameter_record=reference(parameter_path), helper=reference(__file__),
        template=reference(Path(__file__).with_name('run_speed_r1171.py')),
        maximum_entries=1, argv=argv, source_run='R1156', original_path=True,
        actual_state_checkpoint=True, r1187_full_task_path_replayed=False,
        sdk_feedback=True, physics_and_each_step_checks_unchanged=True,
        maximum_sim_sec=120, maximum_worker_wall_sec=120,
        outer_isolation_watchdog_sec=150, cpus=[8, 9], resources=current_resources,
        storage_binding=binding, automatic_retry=False, complete_task_trials=0, lift_tested=False))
    began = time.monotonic()
    # Same 150s outer cleanup/watchdog as R1171; worker wall budget remains 120s.
    receipt = run_isolated(output/'physics', manifest, argv, cpus=[8, 9], timeout_sec=150)
    physics_path = output/'physics/worker_results.json'
    physics = json.loads(physics_path.read_bytes()) if physics_path.exists() else {}
    rounds = physics.get('rounds', [])
    accepted = bool(receipt['passed'] and physics.get('completed_without_numeric_or_limit_failure')
        and physics.get('stability_qualified') and physics.get('trajectory_component_passed')
        and len(rounds) == 1 and rounds[0]['trajectory_component'].get('action_state') == 3)
    result = dict(accepted=accepted, isolation=receipt,
        physics=reference(physics_path) if physics_path.exists() else None,
        source_manifest=reference(manifest), parameter_record=reference(parameter_path),
        prepared_trajectory_duration_sec=data['duration_sec'], historical_main_duration_sec=191.445085375,
        trajectory_duration_ratio=191.445085375/data['duration_sec'],
        wall_sec=time.monotonic()-began, measured_physics_wall_sec=physics.get('physics_wall_sec'),
        total_physical_steps=physics.get('total_physical_steps'),
        termination=rounds[0].get('termination') if rounds else None,
        stability_measurements=rounds[0].get('stability_measurements') if rounds else None,
        source_run='R1156', r1187_full_task_path_replayed=False,
        complete_task_trials=0, full_task_success=False, lift_tested=False)
    write_new(output/'results.json', result)
    storage.validate(output, expected=binding)
    print(json.dumps(result))
    return 0 if accepted else 2


if __name__ == '__main__':
    raise SystemExit(main())
