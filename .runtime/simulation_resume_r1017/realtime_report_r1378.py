"""Host-only sealed-evidence assessment; no task, service or physics control.

Only main() writes, to the new verified SSD report directory. Do not import
production algorithms or reread full trajectories. Missing history stays partial.
"""
import base64
import hashlib
import json
import math
from pathlib import Path
import sys

import numpy as np

W = Path('/home/zhuyupei/alicia_wa_full/.worktrees/protocol-v3-upgrade')
sys.path.insert(0, str(W))
from simulation_validation.evidence import reference, write_new
from simulation_validation.gpu_session_service import unit_info
from simulation_validation.isolation import _storage

C = Path('/home/zhuyupei/ssd_data/实验记录/Robot-Controller/maintenance/'
         'simulation_supplement_completion_20261109T041430Z')
OUT = C/'realtime_assessment_r1376/report'
HISTORY = C/'realtime_history_r1377/experiments/history/physics'
SOURCE_SHA = 'c3bf21b50a7838d91fdc066d2034f16be76b0081a306f042074095e8f5613d3a'
PERF = {
    'A': ('1351', '1346', '1348', '3255096324e11f50740fd9a136ee13fd2ae99947c6ff7fba6f366216de081ee7'),
    'B': ('1359', '1354', '1356', '879e8531670e70d0aa7e883c35f9de47600dd3c2c177d2908bd79d7218b23728'),
}
TARGET = 1./15.
READS = {}


def require(ok, reason):
    if not ok:
        raise ValueError(reason)


def read(path, expected=None, lines=False, optional=False):
    path = Path(path)
    if optional and not path.exists():
        return None, None
    require(path.is_file() and path.resolve(strict=True) == path.absolute(),
            'noncanonical/missing evidence: '+str(path))
    before = path.stat()
    require(before.st_size <= 16*1024*1024, 'bounded small evidence required: '+str(path))
    raw = path.read_bytes()
    after = path.stat()
    ident = (before.st_dev, before.st_ino, before.st_size, before.st_mtime_ns)
    require(ident == (after.st_dev, after.st_ino, after.st_size, after.st_mtime_ns),
            'evidence changed while reading: '+str(path))
    digest = hashlib.sha256(raw).hexdigest()
    require(expected is None or digest == expected, 'frozen SHA differs: '+str(path))
    READS[str(path)] = (ident, digest)
    ref = dict(path=str(path), sha256=digest)
    if lines:
        require(not raw or raw.endswith(b'\n'), 'unsealed JSONL tail: '+str(path))
        return [json.loads(row) for row in raw.splitlines()], ref
    return json.loads(raw), ref


def positive(value):
    return isinstance(value, (int, float)) and not isinstance(value, bool) and math.isfinite(value) and value > 0


def summary(values):
    if not values:
        return dict(count=0, available=False)
    require(all(isinstance(x, (int, float)) and not isinstance(x, bool)
                and math.isfinite(x) and x >= 0 for x in values), 'invalid measured durations')
    a = np.asarray(values, dtype=float)
    p50, p95, p99 = np.percentile(a, [50, 95, 99])
    return dict(count=len(values), available=True, unit='seconds',
        mean=float(np.mean(a)), p50=float(p50), p95=float(p95),
        p99=float(p99), maximum=float(np.max(a)), minimum=float(np.min(a)),
        over_15hz_period_count=int(np.sum(a > TARGET)),
        over_15hz_period_fraction=float(np.mean(a > TARGET)),
        percentile_method='numpy.percentile default linear')


def render_metrics(physics, expected_count=None, expected_run=None, optional=False):
    rows, events_ref = read(physics/'render_channel/events.jsonl', lines=True, optional=optional)
    if rows is None:
        return dict(available=False, reason='render events missing; no metrics inferred')
    binding, binding_ref = read(physics/'render_channel/binding.json')
    require(all(type(r.get('frame_index')) is int and r['frame_index'] == i
                for i, r in enumerate(rows)), 'render frame indices must be continuous from zero')
    require(len(rows) <= 6000, 'finite render bound exceeded')
    for r in rows:
        for k in ('session_id', 'run_id', 'scene_sha256'):
            require(r[k] == binding[k], 'render binding mismatch: '+k)
        require(r['model_sha256'] == binding['manifest']['model_sha256'], 'render model differs')
        require(expected_run is None or r['run_id'] == expected_run, 'render/performance run differs')
        require(type(r['stamp_ns']) is int and type(r['epoch_ns']) is int
                and r['stamp_ns'] == r['epoch_ns']+round(r['simulation_time_sec']*1e9),
                'original integer exposure stamp differs')
        require(r.get('time_source') == 'original_Ubuntu_capture_no_restamp', 'capture restamped')
        require(type(r['received_monotonic_ns']) is int, 'missing original receive clock')
    require(all(a['stamp_ns'] < b['stamp_ns'] and a['received_monotonic_ns'] < b['received_monotonic_ns']
                for a, b in zip(rows, rows[1:])), 'source/receive order differs')
    cold = rows[0] if rows else None
    warm = rows[1:]
    metrics = {k: summary([r[k] for r in warm]) for k in
               ('roundtrip_sec', 'render_sec', 'encode_sec', 'consumer_read_validate_sec')}
    residuals = [r['roundtrip_sec']-r['render_sec']-r['encode_sec']-r['consumer_read_validate_sec'] for r in warm]
    # Different hosts supply local duration measurements; a negative residual
    # would preclude an additive decomposition and must never be clipped away.
    residual = dict(available=False, reason='negative cross-domain duration residual')
    if all(x >= 0 for x in residuals):
        residual = dict(summary(residuals), interpretation='unseparated dispatch, queue, transport, broker, scheduling and spool overhead; not pure network latency')
    complete = expected_count is not None and len(rows) == expected_count
    return dict(available=True, events=events_ref, scene_binding=binding_ref,
        actual_frame_count=len(rows), expected_frame_count=expected_count,
        exact_expected_count=complete, indices_continuous=True,
        first_frame_index=cold['frame_index'] if cold else None,
        last_frame_index=rows[-1]['frame_index'] if rows else None,
        warm_frame_indices=list(range(1, len(rows))),
        first_session_frame=(dict(frame_index=0,
            **{k: cold[k] for k in ('roundtrip_sec', 'render_sec', 'encode_sec',
                                   'consumer_read_validate_sec', 'selected_capture_wall_budget_sec')}) if cold else None),
        first_frame_is_gpu_hardware_cold_claimed=False,
        warm_definition='all and only frame_index > 0; chosen before measuring',
        warm=metrics, warm_residual=residual,
        original_warm_2s_exceed_count=sum(r['roundtrip_sec'] > 2. for r in warm),
        observed_p95_15hz_target_met=(metrics['roundtrip_sec'].get('p95', float('inf')) <= TARGET if warm else None),
        completion_interarrival=summary([(b['received_monotonic_ns']-a['received_monotonic_ns'])/1e9
                                        for a, b in zip(rows, rows[1:])]),
        interarrival_scope='observed consumer completions including producer/task pacing and idle intervals; not isolated renderer capacity')


def gpu_description(physics, expected_run):
    paths = sorted((physics/'gpu_requests').glob('*/request.json'))
    require(len(paths) == 2, 'expected precisely two original task GPU requests')
    jobs = []
    for path in paths:
        q, qref = read(path)
        r, rref = read(path.parent/'response.json')
        recv, recvref = read(path.parent/'received.json')
        ack, ackref = read(path.parent/'consumed.json')
        request_raw = base64.b64decode(q['request_b64'], validate=True)
        response_raw = base64.b64decode(r['response_b64'], validate=True)
        require(hashlib.sha256(request_raw).hexdigest() == q['request_sha256'], 'GPU request bytes differ')
        require(hashlib.sha256(response_raw).hexdigest() == r['response_sha256'] == ack['response_sha256'], 'GPU response/consumed bytes differ')
        for k in ('session_id', 'job_id', 'run_id', 'model_sha256', 'request_sha256', 'worker_id'):
            require(q[k] == r[k], 'GPU request/reply identity differs: '+k)
        require(q['run_id'] == expected_run and recv['reply'] == r, 'GPU receipt/run differs')
        require(r['network_all_cuda'] is True and r['cpu_fallback'] is False, 'nonqualified GPU backend')
        payload, response = json.loads(request_raw), json.loads(response_raw)
        require(payload['request_id'] == response['request_id']
                and payload['snapshot_stamp_sec'] == response['snapshot_stamp_sec'], 'GPU original request identity differs')
        e2e = (recv['received_monotonic_ns']-q['created_monotonic_ns'])/1e9
        require(abs(e2e-recv['ubuntu_end_to_end_sec']) < 1e-9, 'GPU Ubuntu monotonic duration differs')
        require(ack['monotonic_ns'] >= recv['received_monotonic_ns'], 'GPU consumed before received')
        jobs.append(dict(job_id=q['job_id'], request_id=payload['request_id'], inference_ordinal=r['inference_ordinal'],
            references=dict(request=qref, response=rref, received=recvref, consumed=ackref),
            request_bytes_sha256=q['request_sha256'], response_bytes_sha256=r['response_sha256'],
            ubuntu_end_to_end_sec=e2e, worker_elapsed_sec=r['worker_elapsed_sec'],
            original_service_ms={k: response[k] for k in ('preprocess_ms', 'inference_ms', 'postprocess_ms', 'server_total_ms')},
            network_all_cuda=True, cpu_fallback=False,
            candidate_count=len(response['candidates'])))
    return dict(task_request_count=len(jobs), jobs=jobs, low_sample_description_only=True,
        p95_or_15hz_acceptance_applied=False,
        scope='two task predictions per run; activation historical qualification excluded',
        timing_domains='Ubuntu e2e uses one Ubuntu monotonic clock; WSL worker elapsed includes predict_batch, explicit CUDA synchronize and response serialization; original inference_ms is not claimed to be pure GPU kernel-event time; server wall epoch is not subtracted from MuJoCo source stamps')


def sealed_case(case):
    perf_n, link_n, task_n, digest = PERF[case]
    data, perf_ref = read(C/('performance_r'+perf_n)/'results.json', expected=digest)
    require(data['analysis_complete'] is True and data['source_manifest']['sha256'] == SOURCE_SHA,
            'sealed performance/source incomplete')
    run = data['run']
    physics = C/('link_r'+link_n)/'experiments'/('gpu_render_task_r'+task_n)/'physics'
    worker, worker_ref = read(physics/'worker_results.json')
    require(worker['run_id'] == run['run_id'] and worker['finalization_complete'] is True, 'unsealed physical run')
    main, whole = run['main_motion'], run['whole_run']
    require(main['terminal_success'] is True and positive(main['wall_sec']) and positive(whole['physics_wall_sec']), 'missing actual main feedback interval')
    require(worker_ref == run['inputs']['worker_results'], 'sealed worker bytes differ from performance')
    physical_rtf = whole['source_elapsed_sec']/whole['physics_wall_sec']
    return dict(case_id=case, sealed_performance=perf_ref, worker_results=worker_ref, run_id=run['run_id'],
        physical_main=dict(source_sec=main['sim_sec'], wall_sec=main['wall_sec'],
            rtf=main['sim_sec']/main['wall_sec'], platform_1x_target_met=main['sim_sec']/main['wall_sec'] >= 1.,
            pure_mj_step_work_sec=main['mj_step_work_sec'], scope=main['scope']),
        physical_whole=dict(source_sec=whole['source_elapsed_sec'], wall_sec=whole['physics_wall_sec'],
            rtf=physical_rtf, platform_1x_target_met=physical_rtf >= 1.,
            outer_isolation_wall_sec=whole['outer_isolation_wall_sec'],
            pure_mj_step_work_sec=run['trajectory_samples']['recorded_step_work_sec']),
        render=render_metrics(physics, worker['rgbd_final_metrics']['frames'], run['run_id']),
        sensor_capture=dict(summary_only=worker['rgbd_final_metrics']['sensor_process'],
            per_frame_percentiles_available=False, scope='original exposure through sensor parent packet decode; broader than render channel roundtrip'),
        pipeline=worker['rgbd_final_metrics']['pipeline'],
        rpc=run['rpc'], gpu=gpu_description(physics, run['run_id']),
        original_task_result=worker.get('original_task_result'), independent_closure_pass_does_not_change_original_result=True,
        trajectory_reread=False, trajectory_reference_inherited_from_sealed_performance=run['inputs']['trajectory'])


def history_description():
    raw, ref = read(HISTORY/'history_results.json', optional=True)
    host, host_ref = read(C/'realtime_history_r1377/results.json', optional=True)
    result = dict(history_results=ref, host_results=host_ref,
        history_complete=False, acceptance='missing_or_partial',
        render=render_metrics(HISTORY, 120, optional=True),
        missing_full_result_not_passed=True)
    if raw is None:
        result['reason'] = 'history_results.json absent; completed render rows alone do not establish optical/zero-step acceptance'
        return result
    require(raw.get('input_reference'), 'missing historical input reference')
    inputs, input_ref = read(raw['input_reference']['path'], expected=raw['input_reference']['sha256'])
    require(input_ref == raw['input_reference'], 'historical input binding differs')
    captures = inputs['captures']
    complete = (raw.get('frames') == 120 and len(captures) == 120
                and len(raw.get('checks', [])) == 120 and result['render'].get('exact_expected_count') is True)
    require(all(type(c.get('number')) is int and c['number'] == i
                for i, c in enumerate(raw.get('checks', []))), 'history check numbering differs')
    if complete:
        rows, _ = read(HISTORY/'render_channel/events.jsonl', lines=True)
        for row, check, capture in zip(rows, raw['checks'], captures):
            require(row['stamp_ns'] == capture['stamp_ns'] == check['original_stamp_ns']
                    and check['original_frame_index'] == capture['original_frame_index']
                    and row['sequence'] == capture['sequence'], 'historical capture/check/return correspondence differs')
        require(raw.get('ubuntu_physical_steps') == 0 and raw.get('complete_task_trials') == 0,
                'history must not step or start task')
        require(raw.get('all_state_bytes_unchanged') is True and raw.get('all_source_stamps_unchanged') is True,
                'historical state/source contract failed')
        require(math.isclose(raw['warm_roundtrip_p95_sec'], result['render']['warm']['roundtrip_sec']['p95'], abs_tol=1e-12),
                'history/default-linear percentile differs')
    result.update(input_reference=input_ref, history_complete=complete,
        acceptance=('complete_original_results' if complete else 'missing_or_partial'),
        original_sensor_contract_passed=raw.get('sensor_contract_passed'),
        original_realtime_15hz_target_passed=raw.get('realtime_15hz_target_passed'),
        original_combined_accepted=raw.get('accepted'), original_wall_sec=raw.get('wall_sec'),
        original_zero_physics=raw.get('ubuntu_physical_steps'),
        all_original_state_bytes_unchanged=raw.get('all_state_bytes_unchanged'),
        all_original_source_stamps_unchanged=raw.get('all_source_stamps_unchanged'),
        source_and_trace_byte_validation_inherited_from_original_history=True,
        original_trace_not_reread_by_report=True)
    if host is not None:
        result['host_source_manifest_sha256'] = host.get('source_manifest_sha256')
        require(host.get('source_manifest_sha256') in (None, SOURCE_SHA), 'history host source differs')
    isolation, isolation_ref = read(HISTORY/'isolation_result.json', optional=True)
    session, session_ref = read(C/'realtime_history_r1377/session.json', optional=True)
    result.update(isolation=isolation_ref, session=session_ref)
    if complete:
        require(isolation is not None and isolation.get('passed') is True
                and isolation.get('source_manifest_sha256') == SOURCE_SHA,
                'history actual isolated source binding differs')
        require(session is not None and session['source_manifest']['sha256'] == SOURCE_SHA,
                'history actual session source differs')
        result['isolated_measurement_wall_sec'] = isolation['wall_sec']
        result['host_measurement_wall_sec'] = host.get('wall_sec') if host else None
    resources = HISTORY/'resources.txt'
    if resources.is_file():
        result['ubuntu_process_resources'] = dict(reference=reference(resources),
            observations=[line.strip() for line in resources.read_text().splitlines()
                if any(key in line for key in ('User time', 'System time', 'Percent of CPU',
                    'Elapsed', 'Maximum resident', 'File system inputs', 'File system outputs'))],
            scope='GNU time for this Ubuntu isolated history process; excludes Windows/WSL and other host processes')
    return result


def main():
    manifest, source_ref = read(C/'source_manifest_r1341.json', expected=SOURCE_SHA)
    criteria, criteria_ref = read(C/'realtime_assessment_r1376/criteria.json')
    require('canonical_source_sha256' in manifest, 'unexpected source manifest')
    source_refs = {}
    for rel in ('render_history.py', 'render_channel.py', 'render_broker.py', 'sensor_process.py', 'gpu_wsl_worker.py'):
        path = W/'simulation_validation'/rel
        binding = reference(path)
        require(manifest['canonical_source_sha256'][str(path)] == binding['sha256'], 'measured frozen source changed: '+rel)
        source_refs[rel] = binding
    tasks = ['simulation-gpu-render-task-r1348.service', 'simulation-gpu-render-task-r1356.service',
             'simulation-gpu-render-task-r1364.service', 'simulation-render-data-r1377.service']
    states = {}
    for task in tasks:
        state = unit_info(task)
        require(state.get('ActiveState') in ('inactive', 'failed') and state.get('MainPID') == '0',
                'report requires task/history final inactive: '+task)
        states[task] = {k: state[k] for k in ('ActiveState', 'MainPID')}
    cases = [sealed_case(case) for case in ('A', 'B')]
    history = history_description()
    for path, (identity, digest) in READS.items():
        p = Path(path); st = p.stat()
        require(identity == (st.st_dev, st.st_ino, st.st_size, st.st_mtime_ns)
                and reference(p)['sha256'] == digest, 'evidence changed before report sealing: '+path)
    report = dict(schema=1, kind='separate_realtime_evidence_assessment', helper=reference(__file__),
        source_manifest=source_ref, measured_source_files=source_refs, criteria=criteria_ref,
        units_final_inactive=states, cases=cases, finite_history=history,
        percentile_method='numpy.percentile default linear; p50,p95,p99; cold frame0 separate',
        realtime_goal=dict(period_sec=TARGET, basis='1/15 second from existing 15Hz historical capture target',
            source_reference=source_refs['render_history.py'], task_safety_gate=False,
            original_history_test='warm roundtrip p95 <= 1/15 second; optical/state checks independent',
            proposed_new_safety_thresholds=False),
        platform_1x=dict(definition='actual MuJoCo source seconds / same-interval host wall seconds >= 1',
            scope='simulation platform throughput benchmark only', production_robot_pass_inferred=False,
            simulation_speed_source_time_or_virtual_feedback_transfer_to_production=False),
        timing_boundaries=dict(
            render_roundtrip='original Ubuntu exposure monotonic timestamp to Ubuntu full response read/decode/identity and pixel validation; includes dispatch/queue/transport/spool',
            render_worker='Windows state restore, mj_forward, RGB/depth rendering, copy and state checks plus scheduling; not pure GPU kernel time',
            encode_worker='separate Windows local encoding duration',
            consumer='Ubuntu response file read, JSON/base64/decode and validation',
            broker_ack='broker stores response then waits for matching consumer consumed receipt before HTTP accepted; renderer receipt of final HTTP accepted is outside render roundtrip',
            lease='request.created_monotonic_ns to lease.claimed_monotonic_ns can measure Ubuntu dispatch-to-claim; not cross-host one-way latency',
            rpc='whole-run counters only; parent wall includes child work and waiting, not pure compute; parent/child durations are not additive'),
        blind_spots=[
            'No synchronized cross-host one-way network latency or pure GPU event-time attribution.',
            'Render roundtrip excludes later production perception handling; complete sensor capture has total/max but no per-frame percentiles.',
            'Sequential one-outstanding-frame channel caps queue to one; passing does not establish load tolerance under concurrent producers.',
            'A/B source-time planning diagnostics are not host realtime latency measurements.',
            'Each A/B GPU sample has only two task predictions; report exact durations, no percentile or 15Hz verdict.',
            '120 historical frames are a finite component check, not long-tail reliability, full concurrent-task realtime or production robot acceptance.',
            'RTF and observed interarrival include actual pacing/wait/recording under recorded load; different paths/scenes cannot establish a single-cause speed improvement.',
        ],
        production_source_modified=False, physical_steps_started_by_report=0,
        full_task_success_inferred=False, hardware_connected=False, lift_tested=False,
        evidence_references=[dict(path=path, sha256=digest) for path, (_, digest) in sorted(READS.items())])
    storage, binding = _storage(OUT, 'ssd')
    OUT.mkdir()
    report['storage_binding'] = binding
    ref = write_new(OUT/'results.json', report)
    warm = history['render'].get('warm', {}).get('roundtrip_sec', {})
    text = '实时性能独立测量（算法、仿真与生产参数未修改）。\n\n'
    if history['history_complete']:
        text += (f"固定120历史状态：成像/状态检查{history['original_sensor_contract_passed']}，"
            f"物理步数{history['original_zero_physics']}；暖帧119个，"
            f"往返p50={warm['p50']*1000:.3f} ms、p95={warm['p95']*1000:.3f} ms、"
            f"最大={warm['maximum']*1000:.3f} ms。"
            f"超过1/15秒的暖帧{warm['over_15hz_period_count']}个；"
            f"既有15Hz目标通过={history['original_realtime_15hz_target_passed']}。\n\n")
    else:
        text += '新历史测量缺失或不完整，不能给出通过结论。\n\n'
    for row in cases:
        text += (f"{row['case_id']}：实际主运动实时倍率{row['physical_main']['rtf']:.4f}；"
            f"整物理段倍率{row['physical_whole']['rtf']:.4f}。\n\n")
    text += ('1倍实时是仿真平台吞吐目标，66.7 ms来自15Hz仿真采样周期。'
        '本报告未判断真机生产链路合格与否。两轮GPU预测各只有2个任务样本，'
        '不套用15Hz门限，也不作p95验收。\n\n'
        '往返包含暂存、领取、渲染编码、回传与Ubuntu解码校验；不包含后续全部感知、'
        '规划和最终写盘。Windows渲染时长包含状态还原、mj_forward、读回及调度，'
        '不能称为纯GPU核执行时间。详细分项、计时域、盲点、来源与SHA256见results.json。\n')
    (OUT/'SUMMARY.md').write_text(text, encoding='utf-8')
    storage.validate(OUT, expected=binding)
    print(json.dumps(dict(report=ref, history_complete=history['history_complete'],
        historical_realtime_passed=history.get('original_realtime_15hz_target_passed'),
        production_robot_pass_inferred=False), ensure_ascii=False, allow_nan=False))


if __name__ == '__main__':
    main()
