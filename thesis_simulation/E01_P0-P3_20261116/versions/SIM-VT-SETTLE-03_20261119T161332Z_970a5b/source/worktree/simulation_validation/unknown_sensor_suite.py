"""Finite unknown-object sensor preflight; default plan is read-only.

This entry is deliberately named sensor_suite: it does not implement a grasp
controller or substitute for the still-unimplemented complete task adapter.
"""
import argparse
import json
import os
from pathlib import Path
import signal
import time
import uuid

from .evidence import reference, write_new
from .isolation import _storage, run_isolated
from .regular_box_scenarios import make_cases, validate_case, confirmed_geometry


def classify(isolation, result):
    """Report the first observed failure without calling it a failed grasp."""
    if (isolation.get('source_changed') or isolation.get('import_violations')
            or isolation.get('boundary_attempts')):
        return 'isolation_or_source_failure'
    if isolation.get('returncode') == 124:
        return 'sensor_worker_timeout'
    if result and result.get('sensor_acceptance') is False:
        return 'virtual_camera_input_rejected'
    if not isolation.get('passed') or not result:
        return 'sensor_worker_error'
    if result.get('sensor_acceptance') is not True:
        return 'missing_sensor_acceptance'
    return 'sensor_preflight_passed'


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('operation', choices=('plan', 'run'), nargs='?', default='plan')
    parser.add_argument('--output', type=Path, required=True)
    parser.add_argument('--source-manifest', type=Path, required=True)
    parser.add_argument('--seed', type=int, default=20261104)
    parser.add_argument('--count', type=int, default=9)
    parser.add_argument('--cpus', default='4,6')
    parser.add_argument('--timeout-sec', type=float, default=90.)
    args = parser.parse_args()
    if not 0 < args.timeout_sec <= 300:
        raise ValueError('sensor round budget must be within 300 seconds')
    cpus = [int(value) for value in args.cpus.split(',')]
    if not cpus or not set(cpus) <= os.sched_getaffinity(0):
        raise ValueError('unavailable CPU affinity')
    cases = [validate_case(c) for c in make_cases(args.seed, args.count)]
    selected = confirmed_geometry()
    storage, binding = _storage(args.output, 'ssd')
    plan = dict(schema=1, kind='bounded_unknown_sensor_preflight', operation=args.operation,
                source_manifest=reference(args.source_manifest), storage_binding=binding,
                seed=args.seed, planned_scenes=len(cases), cpus=cpus,
                timeout_per_round_sec=args.timeout_sec, maximum_worker_wall_sec=len(cases)*args.timeout_sec,
                stage_scope='sensor input validation only; no perception or task execution',
                stop_on_first_input_failure=True, auto_retry=False, hardware_connected=False,
                production_modified=False, world_truth_private=True, eligibility='not_checked',
                grasp_executed=False, lift_tested=False,
                selected_geometry=selected['selected_geometry'],
                runnable=selected['unknown_object_physics_ready'],
                blocked_reason=selected['reason'])
    if args.operation == 'plan':
        print(json.dumps(plan, ensure_ascii=False, indent=2))
        return 0
    if not selected['unknown_object_physics_ready']:
        raise RuntimeError('confirmed_A_model_required: '+selected['reason'])
    args.output.mkdir()
    write_new(args.output / 'plan.json', plan)
    write_new(args.output / 'private_scenarios.json', cases)
    summaries = []
    stopped = False

    def interrupted(signum, frame):
        raise InterruptedError('operator interrupted bounded sensor preflight')

    signal.signal(signal.SIGINT, interrupted)
    signal.signal(signal.SIGTERM, interrupted)
    with (args.output / 'events.jsonl').open('x', buffering=1) as events:
        def event(name, **fields):
            events.write(json.dumps(dict(event=name, utc_ns=time.time_ns(),
                                         monotonic_ns=time.monotonic_ns(), **fields)) + '\n')
        for case in cases:
            storage.validate(args.output, expected=binding)
            directory = args.output / case['case_id']
            directory.mkdir()
            case_path = directory / 'private_case.json'
            write_new(case_path, case)
            run_id = 'mujoco-' + uuid.uuid4().hex
            event('sensor_round_started', run_id=run_id, case_id=case['case_id'])
            result, error = None, None
            try:
                isolation = run_isolated(directory / 'sensor', args.source_manifest,
                    ['-m', 'simulation_validation.virtual_rgbd', '--case', str(case_path),
                     '--run-id', run_id], cpus=cpus, timeout_sec=args.timeout_sec)
                path = directory / 'sensor/results.json'
                if path.exists():
                    result = json.loads(path.read_bytes())
                    if result.get('run_id') != run_id:
                        raise ValueError('sensor result identity mismatch')
                status = classify(isolation, result)
            except (Exception, KeyboardInterrupt) as exc:
                stopped = isinstance(exc, (InterruptedError, KeyboardInterrupt))
                status = 'interrupted' if stopped else 'sensor_worker_error'
                error = dict(type=type(exc).__name__, message=str(exc))
                isolation = dict(passed=False, returncode=None)
            summary = dict(case_id=case['case_id'], run_id=run_id, status=status,
                           first_failure_stage=None if status == 'sensor_preflight_passed' else status,
                           isolation=isolation, error=error, grasp_executed=False,
                           algorithm_started=False, lift_tested=False, full_task_end_to_end=False,
                           sensor_results=reference(directory / 'sensor/results.json') if result else None,
                           metrics=result.get('metrics') if result else None)
            trajectory = directory / 'sensor/trajectory.jsonl'
            summary['raw_trajectory'] = reference(trajectory) if trajectory.exists() else None
            write_new(directory / 'results.json', summary)
            (directory / 'analysis_summary.md').write_text(
                '传感器预检结果：' + status + '。未执行未知物体算法、抓取或抬升。\n\n'
                + json.dumps(summary, ensure_ascii=False, indent=2) + '\n')
            (directory / 'events.jsonl').write_text(json.dumps(dict(
                event='sensor_round_ended', run_id=run_id, status=status,
                monotonic_ns=time.monotonic_ns())) + '\n')
            summaries.append(summary)
            event('sensor_round_ended', run_id=run_id, status=status)
            print(json.dumps(dict(run_id=run_id, status=status), ensure_ascii=False), flush=True)
            if status != 'sensor_preflight_passed':
                break
        remaining = [dict(case_id=c['case_id'], status='not_executed',
                          reason='batch_stopped_after_first_input_or_infrastructure_failure')
                     for c in cases[len(summaries):]]
        event('bounded_suite_ended', attempted=len(summaries), unexecuted=len(remaining))
    passed = len(summaries) == len(cases) and all(
        s['status'] == 'sensor_preflight_passed' for s in summaries)
    results = dict(schema=1, sensor_preflight_passed=passed, planned_scenes=len(cases),
                   attempted=summaries, unexecuted=remaining, operator_stopped=stopped,
                   grasp_executed=False, lift_tested=False, full_task_end_to_end=False,
                   auto_retry=False, hardware_connected=False,
                   remaining_stages=['production_unknown_perception', 'supplemental_view_and_grasp_reachability',
                                     'isolated_MoveIt_and_production_task_state_machine', 'closure_verification'])
    write_new(args.output / 'results.json', results)
    lines = ['# 未知物体虚拟传感器有限批次', '',
             '仅做输入预检。物体真值只供世界生成器；未知物体算法本批次未启动。',
             f'计划 {len(cases)}，实际预检 {len(summaries)}，未执行 {len(remaining)}。',
             '不把传感器失败记作抓取失败；不因失败自动改参数或追加重试。', '',
             '| 场景 | 状态 | run_id |', '|---|---|---|']
    lines += [f"| {s['case_id']} | {s['status']} | {s['run_id']} |" for s in summaries]
    lines += [f"| {s['case_id']} | not_executed | — |" for s in remaining]
    lines += ['', '未完成：未知感知、补视/抓取可达性、完整 MoveIt/任务状态机和闭合验收。',
              '抬升不在本批范围内。Windows 显示未被本批发布或更新。']
    (args.output / 'analysis_summary.md').write_text('\n'.join(lines) + '\n')
    storage.validate(args.output, expected=binding)
    return 0 if passed else 1


if __name__ == '__main__':
    raise SystemExit(main())
