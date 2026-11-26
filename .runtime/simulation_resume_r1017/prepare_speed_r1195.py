"""Prepare one 2x component on R1156 state/path; root executes, no physics here."""
import json
from pathlib import Path
import sys

W = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(W))
from simulation_validation.evidence import checked_path, reference, write_new
from simulation_validation.isolation import _storage, run_isolated
from simulation_validation.simulation_parameter_record import historical_contract_record


def require(condition, reason):
    if not condition:
        raise ValueError(reason)


def main():
    campaign = Path(Path('/tmp/simulation_current_campaign_path').read_text().strip())
    original = campaign/'link_r1154/experiments/gpu_render_task_r1156/physics'
    output = campaign/'main_motion_prepare_r1195'
    manifest = campaign/'source_manifest_r1193.json'
    checks_path = campaign/'simulation_speed_checks_r1193/results.json'
    parameter_path = campaign/'simulation_speed_parameters_r1192/derived_parameters.json'
    plan_path = campaign/'simulation_speed_plan_r1192/criteria.json'
    require(json.loads(checks_path.read_bytes())['all_passed'] is True,
            'new source-bound component checks did not pass')
    parameter_ref = reference(parameter_path)
    historical_contract_record(parameter_ref, allow_measured_policy_derivation=True)
    record = json.loads(parameter_path.read_bytes())
    require(record['simulation_derivation']['policy'] == 'arm_main_speed_2x_v1'
            and record['simulation_derivation']['plan'] == reference(plan_path),
            'exact new 2x parameter plan required')
    cfg = json.loads((original/'configuration_criteria.json').read_bytes())
    argv = ['-m', 'simulation_validation.main_motion_speed_diagnostic',
        '--baseline', str(original/'round_00/results.json'),
        '--queries', str(original/'production_graph/native_moveit/queries.jsonl'),
        '--query-sequence', '4440', '--checkpoint-step', '55954',
        '--parameter-record', str(parameter_path),
        '--native-build', str(checked_path(cfg['native_moveit_build'])),
        '--contact-request', str(original/'production_graph/planning_diagnostics/00581_request.bin'),
        '--contact-response', str(original/'production_graph/planning_diagnostics/00581_response.bin')]
    storage, binding = _storage(output, 'ssd')
    output.mkdir()
    write_new(output/'criteria.json', dict(source_manifest=reference(manifest),
        plan=reference(plan_path), parameter_record=parameter_ref, checks=reference(checks_path),
        helper=reference(__file__), template=reference(Path(__file__).with_name('prepare_speed_r1168.py')),
        argv=argv, physical_steps=0, only_one_native_retime=True,
        source_run='R1156', source_checkpoint_step=55954, source_query_sequence=4440,
        r1187_full_task_path_replayed=False, complete_task_trials=0,
        maximum_component_sim_sec=120, maximum_component_wall_sec=120,
        automatic_retry=False, storage_binding=binding))
    receipt = run_isolated(output/'prepared', manifest, argv, cpus=[8, 9], timeout_sec=90)
    prepared_path = output/'prepared/prepared.json'
    result = dict(prepared=bool(receipt['passed'] and prepared_path.exists()),
        isolation=receipt, record=reference(prepared_path) if prepared_path.exists() else None,
        source_run='R1156', r1187_full_task_path_replayed=False, physical_steps=0)
    write_new(output/'results.json', result)
    storage.validate(output, expected=binding)
    print(json.dumps(result))
    return 0 if result['prepared'] else 2


if __name__ == '__main__':
    raise SystemExit(main())
