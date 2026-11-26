"""Analyze only sealed R1224 performance; never start services or physics.

The R1213 comparison reads its saved summary only. The inherited analyzer
streams the current trajectory once and binds actual action feedback, source
clock, original trajectory SHA256 and exact physical-step order/counts.
"""
import importlib.util
import json
from pathlib import Path
import sys

W = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(W))
from simulation_validation.evidence import reference, write_new
from simulation_validation.isolation import _storage

C = Path('/home/zhuyupei/ssd_data/实验记录/Robot-Controller/maintenance/'
         'simulation_supplement_completion_20261109T041430Z')
P = C/'link_r1222/experiments/gpu_render_task_r1224/physics'
OUT = C/'performance_r1227'
HELPER = W/'.runtime/simulation_resume_r1017/performance_r1204.py'
HELPER_SHA = 'ed37534ea9f76b646dfe1539e620c47e41269408e75368f05681be60855ecc6c'


def require(condition, message):
    if not condition:
        raise ValueError(message)


def main():
    # Read-only preconditions precede output creation. No live/unsealed trace
    # may be summarized as final evidence.
    helper_ref = reference(HELPER)
    require(helper_ref['sha256'] == HELPER_SHA, 'sealed analyzer source changed')
    spec = importlib.util.spec_from_file_location('sealed_performance_r1227', HELPER)
    analyzer = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(analyzer)
    sealed = analyzer.sealed_inputs(P)
    _, sealed_data, _, _ = sealed
    source_ref = reference(C/'source_manifest_r1219.json')
    require(sealed_data['isolation'].get('source_manifest_sha256') == source_ref['sha256'],
            'R1224 source differs from its frozen R1219 manifest')
    prior_path = C/'performance_r1217/results.json'
    prior, prior_ref, prior_identity = analyzer.stable_json(prior_path)
    require(prior.get('analysis_helper') == helper_ref and
            prior.get('run', {}).get('label') == 'R1213',
            'R1213 summary source/analyzer binding differs')
    run = analyzer.analyze_run('R1224', P, sealed)
    require(analyzer.identity(prior_path) == prior_identity,
            'saved R1213 summary changed during current-run analysis')
    require(reference(C/'source_manifest_r1219.json') == source_ref,
            'frozen current source manifest changed during analysis')
    old, current = prior['run'].get('main_motion'), run.get('main_motion')
    comparable = bool(old is not None and current is not None
                      and old.get('terminal_success') is True
                      and current.get('terminal_success') is True)
    comparison = dict(available=comparable, reference_label='R1213', current_label='R1224',
        reference_main_terminal_success=old.get('terminal_success') if old else None,
        current_main_terminal_success=current.get('terminal_success') if current else None,
        same_interval_definition=True, isolated_single_cause_claimed=False,
        scope='same fourth-action role; different run/revision/load, not a causal speed-only contrast',
        old_trajectory_reread=False)
    if comparable:
        require(old['wall_sec'] > 0 and current['wall_sec'] > 0,
                'successful main-motion wall intervals must be positive')
        comparison.update(old_wall_sec=old['wall_sec'], current_wall_sec=current['wall_sec'],
            actual_main_wall_speedup=old['wall_sec']/current['wall_sec'],
            actual_main_wall_reduction_fraction=1.-current['wall_sec']/old['wall_sec'],
            old_sim_sec=old['sim_sec'], current_sim_sec=current['sim_sec'],
            old_planned_trajectory_sec=old['planned_trajectory_duration_sec'],
            current_planned_trajectory_sec=current['planned_trajectory_duration_sec'])
    else:
        comparison['unavailable_reason'] = 'both original main actions must have actual successful terminal feedback'
    result = dict(schema=1, kind='sealed_R1224_main_motion_performance', run=run,
        source_manifest=source_ref, prior_analysis=prior_ref, main_comparison=comparison,
        helper=reference(__file__), analysis_helper=helper_ref,
        hardware_connected=False, full_task_success=None,
        full_task_success_inferred=False, realtime_acceptance=False,
        whole_task_wall_speedup_attributed_to_speed=False,
        trace_memory='one current sealed trajectory SHA256/statistics pass; no old trajectory read')
    storage, binding = _storage(OUT, 'ssd')
    OUT.mkdir()
    result['storage_binding'] = binding
    write_new(OUT/'results.json', result)
    storage.validate(OUT, expected=binding)
    main_motion = run.get('main_motion')
    print(json.dumps(dict(output=str(OUT/'results.json'), comparison=comparison,
        main_motion_unavailable=run.get('main_motion_unavailable'),
        current_main=(dict(sim_sec=main_motion['sim_sec'], wall_sec=main_motion['wall_sec'],
            physical_steps=main_motion['steps'], terminal_success=main_motion['terminal_success'])
            if main_motion else None)), ensure_ascii=False, allow_nan=False))


if __name__ == '__main__':
    main()
