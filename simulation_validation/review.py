"""Read-only cross-process repeatability review; optional new SSD report file."""
import argparse
import json
from pathlib import Path

from .evidence import reference, read_json, write_new
from .isolation import _storage


def cpu_summary(root):
    aggregate=read_json(reference(root/'result.json'))
    user=system=0.;rss=[]
    for path in sorted(root.glob('case_*/resources.txt')):
        values={line.split(': ',1)[0].strip():line.split(': ',1)[1].strip()
                for line in path.read_text().splitlines() if ': ' in line}
        user+=float(values['User time (seconds)']);system+=float(values['System time (seconds)'])
        rss.append(int(values['Maximum resident set size (kbytes)']))
    samples=read_json(reference(root/'resource_samples.json'))
    return dict(wall_sec=aggregate['wall_sec'],child_user_cpu_sec=user,child_system_cpu_sec=system,
        child_mean_cpu_cores=(user+system)/aggregate['wall_sec'],
        max_single_child_rss_mib=max(rss)/1024,
        min_host_available_memory_gib=min(s['memory']['MemAvailable'] for s in samples)/1024**3,
        sample_count=len(samples),scope='actual worker CPU/RSS; host availability samples; no GPU benchmark')


def review(first,second,rgbd,bootstrap):
    a=read_json(reference(first/'result.json'));b=read_json(reference(second/'result.json'))
    pa=read_json(reference(first/'plan.json'));pb=read_json(reference(second/'plan.json'))
    if pa['catalog']!=pb['catalog'] or pa['source_manifest']!=pb['source_manifest']:
        raise ValueError('repeat batches have different input/source bindings')
    pairs=[]
    for case in pa['case_ids']:
        first_result=read_json(reference(first/case/'case_result.json'))
        second_result=read_json(reference(second/case/'case_result.json'))
        checks={key:first_result[key]==second_result[key] for key in
            ('geometry_sha256','task_sha256','delay_sha256','historical_first_failure','assertions')}
        first_input=read_json(reference(first/case/'recorded_input_evidence.json'))
        second_input=read_json(reference(second/case/'recorded_input_evidence.json'))
        checks['same_recorded_event_bytes']=first_input['events']['sha256']==second_input['events']['sha256']
        checks['same_message_definitions']=first_input['message_definitions']['sha256']==second_input['message_definitions']['sha256']
        pairs.append(dict(case_id=case,record_id=first_result['record_id'],checks=checks,
            passed=all(checks.values()),baseline_admitted=first_result['actual_baseline_admitted_objects'],
            delayed_admitted=first_result['delayed_admitted_objects'],
            event_count=first_input['events_count'],first=reference(first/case/'case_result.json'),
            second=reference(second/case/'case_result.json')))
    rgbd_result=read_json(reference(rgbd/'rgbd_fault_result.json'))
    prefix_result=read_json(reference(bootstrap/'bootstrap_result.json'))
    checks=dict(first_batch=a['recorded_input_acceptance_passed'],second_batch=b['recorded_input_acceptance_passed'],
        distinct_closed_failures=len({p['record_id'] for p in pairs})>=10,
        cross_process_repeats=all(p['passed'] for p in pairs),
        original_rgbd_missing_support=rgbd_result['passed'],bootstrap_failure_reproduced=prefix_result['passed'])
    return dict(schema=1,scope='phase-one recorded component replay acceptance; full terminal failure chains incomplete',
        recorded_component_acceptance_passed=all(checks.values()),checks=checks,cases=pairs,
        first_batch=reference(first/'result.json'),second_batch=reference(second/'result.json'),
        rgbd=reference(rgbd/'rgbd_fault_result.json'),bootstrap=reference(bootstrap/'bootstrap_result.json'),
        resource_first=cpu_summary(first),resource_second=cpu_summary(second),
        original_source_manifest=pa['source_manifest'],catalog=pa['catalog'],
        full_phase_one_terminal_failure_replay_complete=False,
        full_task_state_machine_executed=False,mujoco_mj_step_executed=False,
        complete_robot_dynamics_executed=False,end_to_end_grasp_success=False,
        hardware_access=False,production_deployment_modified=False,
        remaining=['re-execute all recorded first-failure generating stages, including supplemental-view decisions',
            'restore remaining optional geometry/history inputs and complete original planning scenes where retained',
            'phase two virtual joint feedback/MoveIt/MuJoCo and calibrated model/TCP/clock alignment',
            'phase three seeded randomized physical scenarios and failure taxonomy'])


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    for name in ('first','second','rgbd','bootstrap'):parser.add_argument('--'+name,type=Path,required=True)
    parser.add_argument('--output',type=Path)
    args=parser.parse_args()
    result=review(args.first,args.second,args.rgbd,args.bootstrap)
    if args.output:
        storage,binding=_storage(args.output,'ssd')
        ref=write_new(args.output,result);storage.validate(args.output,expected=binding)
        print(json.dumps(dict(report=ref,recorded_component_acceptance_passed=result['recorded_component_acceptance_passed'],
            full_phase_one_terminal_failure_replay_complete=False,cases=len(result['cases'])),ensure_ascii=False))
    else:print(json.dumps(result,ensure_ascii=False,indent=2))
    return 0 if result['recorded_component_acceptance_passed'] else 1


if __name__=='__main__':
    raise SystemExit(main())
