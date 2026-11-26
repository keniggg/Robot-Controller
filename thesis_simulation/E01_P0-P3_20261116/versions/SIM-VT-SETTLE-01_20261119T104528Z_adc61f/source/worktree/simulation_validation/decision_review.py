"""Read-only acceptance inventory for the additional decision-stage evidence."""
import argparse
from pathlib import Path
import json

from .evidence import reference, read_json, write_new
from .isolation import _storage
from .review import cpu_summary


def review(args):
    component_ref = reference(args.components)
    component = read_json(component_ref)
    searches = []
    for root in (args.capture,*args.repeats):
        ref = reference(root/'observation_result.json')
        result = read_json(ref)
        isolated = read_json(reference(root/'isolation_result.json'))
        searches.append(dict(result=ref,isolation=reference(root/'isolation_result.json'),
            passed=result['passed'] and isolated['passed'],mode=result['mode'],
            semantic_sha256=result['semantic_sha256'],input_binding=result['input_binding'],
            source_manifest=result['source_manifest'],resources=result['resources'],
            candidate_count=len(result['output']['candidates']),
            reported_elapsed_sec=result['output']['report']['elapsed_sec'],
            clock_calls=result['clock_call_count']))
    search_passed = (len(searches)>=3 and all(s['passed'] for s in searches)
        and searches[0]['mode']=='actual_monotonic_budget'
        and all(s['mode']=='recorded_offline_clock' for s in searches[1:])
        and len({s['semantic_sha256'] for s in searches})==1
        and all(s['input_binding']==searches[0]['input_binding'] and
                s['source_manifest']==searches[0]['source_manifest'] for s in searches))
    action_batch = read_json(reference(args.actions/'result.json'))
    action_plan = read_json(reference(args.actions/'plan.json'))
    action_cases = []
    inversions = []
    for case_id in action_plan['case_ids']:
        ref = reference(args.actions/case_id/'case_result.json')
        result = read_json(ref)
        isolated = read_json(reference(args.actions/case_id/'isolation_result.json'))
        # Bag reception differences are not RPC latency. Keep signed values;
        # never sort, clamp or rewrite them to make a causal replay pass.
        bad = [row for row in result['exchanges'] if row['recorded_roundtrip_sec']<0]
        inversions.extend(dict(case_id=case_id,**row) for row in bad)
        action_cases.append(dict(case_id=case_id,result=ref,
            isolation=reference(args.actions/case_id/'isolation_result.json'),
            passed=result['replay_acceptance_passed'] and isolated['passed'],
            pairs=result['matched_pairs'],pairing_issues=result['pairing_issues'],
            receive_order_inversions=len(bad),deterministic=result['deterministic'],
            payload_and_timestamps_preserved=result['timestamps_and_payloads_preserved'],
            current_attempt_error_counts=result['current_attempt_error_counts'],
            complete_scene=False,recorded_peer_transport_only=True))
    guards = []
    for root in args.guards:
        ref = reference(root/'failure_guard_result.json')
        result = read_json(ref)
        isolated = read_json(reference(root/'isolation_result.json'))
        guards.append(dict(kind=result['kind'],case_id=result['case_id'],result=ref,
            isolation=reference(root/'isolation_result.json'),
            passed=result['passed'] and isolated['passed'],
            reconstructed_candidates=len(result.get('results',[]))))
    return dict(schema=1,kind='phase_one_decision_replay_checkpoint',
        components=component_ref,recorded_component_acceptance_passed=component['recorded_component_acceptance_passed'],
        numerical_observation_replay_passed=search_passed,searches=searches,
        original_historical_monotonic_trace_recovered=False,
        action_batch=reference(args.actions/'result.json'),action_cases=action_cases,
        all_action_temporal_replays_passed=action_batch['recorded_input_acceptance_passed'],
        action_pairs=sum(c['pairs'] for c in action_cases),
        action_temporal_cases_passed=sum(c['passed'] for c in action_cases),
        action_temporal_cases_total=len(action_cases),receive_order_inversions=inversions,
        actions_resources=cpu_summary(args.actions),guards=guards,
        verification_completed=True,full_phase_one_acceptance_passed=False,
        mock_or_recorded_peer_transport=True,mujoco_mj_step_executed=False,
        complete_robot_dynamic_model_test=False,full_task_state_machine_executed=False,
        end_to_end_grasp_success=False,production_deployment_modified=False,
        hardware_connected=False,gpu_benchmark_performed=False,
        blockers=[
            dict(kind='recording_time_order',cases=sorted({r['case_id'] for r in inversions}),
                 evidence='two original receive-order inversions retained; no causal timing invented'),
            dict(kind='missing_full_planning_scene',cases=action_plan['case_ids'],
                 evidence='saved action requests carry scene diffs; complete scene and IK service exchanges are not reconstructed'),
            dict(kind='partial_terminal_stage_reexecution',
                 evidence='task constructor/callbacks, FK search, configuration/codec/bootstrap guards do not execute the complete supplemental-view/task decision'),
            dict(kind='partial_geometry_history',
                 evidence='case_07 diagnostic RGB-D frames are not all rejected frames; case_10 retains six of sixteen bound candidate inputs')])


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    for name in ('components','capture','actions'):
        parser.add_argument('--'+name,type=Path,required=True)
    parser.add_argument('--repeats',type=Path,nargs='+',required=True)
    parser.add_argument('--guards',type=Path,nargs='+',required=True)
    parser.add_argument('--output',type=Path)
    args = parser.parse_args()
    result = review(args)
    if args.output:
        storage,binding = _storage(args.output,'ssd')
        ref = write_new(args.output,result)
        storage.validate(args.output,expected=binding)
        print(json.dumps(dict(report=ref,full_phase_one_acceptance_passed=False,
            action_pairs=result['action_pairs'],action_temporal_cases_passed=result['action_temporal_cases_passed'],
            numerical_observation_replay_passed=result['numerical_observation_replay_passed']),ensure_ascii=False))
    else:
        print(json.dumps(result,ensure_ascii=False,indent=2))
    # Nonzero means acceptance remains incomplete, not a failed report writer.
    return 0 if result['full_phase_one_acceptance_passed'] else 1


if __name__=='__main__':
    raise SystemExit(main())
