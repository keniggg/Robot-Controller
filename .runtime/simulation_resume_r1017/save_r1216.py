"""Save the sealed R1213 outcome; no service, physics, cleanup or pause action."""
import hashlib
import json
from pathlib import Path
import sys
import time

W = Path('/home/zhuyupei/alicia_wa_full/.worktrees/protocol-v3-upgrade')
sys.path.insert(0, str(W))
from simulation_validation.evidence import checked_path, reference, write_new
from simulation_validation.isolation import _storage


def require(condition, message):
    if not condition:
        raise ValueError(message)


def inactive(info):
    return (isinstance(info, dict) and info.get('ActiveState') in ('inactive', 'failed')
            and str(info.get('MainPID')) == '0')


def main():
    C = Path(Path('/tmp/simulation_current_campaign_path').read_text().strip())
    P = C/'link_r1211/experiments/gpu_render_task_r1213/physics'
    out = C/'checkpoint_r1216'
    # All prerequisites are read and bound before any output directory exists.
    files = dict(
        review=C/'runtime_review_r1214/results.json',
        worker=P/'worker_results.json', isolation=P/'isolation_result.json',
        stepping_finished=P/'stepping_finished.json',
        actual_configuration=P/'configuration_criteria.json',
        runtime_plan=C/'runtime_plan_r1209c/criteria.json',
        source_manifest=C/'source_manifest_r1207c.json',
        candidate_plan=C/'arm_write_barrier_plan_r1206/criteria.json',
        checks=C/'arm_write_barrier_checks_r1207c/results.json',
        original_checks=C/'arm_write_barrier_checks_r1207/results.json',
        native_fixture=C/'arm_write_barrier_fixture_r1208/results.json',
        launch=C/'gpu_render_task_r1210/criteria.json',
        launch_start=C/'gpu_render_task_r1210/start.json',
        qualification=C/'simulation_speed_requalification_r1194/qualification/qualification.json',
        parameters=C/'simulation_speed_parameters_r1192/derived_parameters.json',
        speed_component=C/'main_motion_speed_r1196/results.json')
    refs = {name: reference(path) for name, path in files.items()}
    docs = {name: json.loads(checked_path(ref).read_bytes()) for name, ref in refs.items()}
    review, worker, iso = (docs[name] for name in ('review', 'worker', 'isolation'))
    marker, plan, launch = (docs[name] for name in ('stepping_finished', 'runtime_plan', 'launch'))
    require(review.get('task_output') == str(P), 'review belongs to another task')
    require(review.get('cleanup_complete') is True, 'review cleanup is not complete')
    require(inactive(review.get('task_unit')) and inactive(review.get('task_at_cleanup')),
            'review does not prove the physical task stopped')
    cleanup = review.get('cleanup')
    require(isinstance(cleanup, list) and cleanup
            and all(not row.get('error') and inactive(row.get('after')) for row in cleanup),
            'owned runtime cleanup records are incomplete')
    require(marker.get('kind') == 'mujoco_physical_stepping_finished'
            and marker.get('run_id') == worker.get('run_id')
            and marker.get('real_steps') == worker.get('total_physical_steps')
            and type(worker.get('total_physical_steps')) is int
            and worker['total_physical_steps'] >= 0,
            'matching original physical sealing marker and actual step count required')
    require(iso.get('source_manifest_sha256') == refs['source_manifest']['sha256']
            and review.get('source_manifest') == refs['source_manifest'],
            'isolation/review source manifest binding differs')
    for name in ('worker_results.json', 'isolation_result.json', 'stepping_finished.json'):
        evidence = review.get('evidence', {}).get(name, {})
        original = reference(P/name)
        require(evidence.get('original_path') == original['path']
                and evidence.get('original_sha256') == original['sha256']
                and evidence.get('snapshot', {}).get('sha256') == original['sha256'],
                'reviewed original changed: '+name)
        checked_path(evidence['snapshot'])
    for key, name in (
            ('candidate_plan', 'candidate_plan'), ('candidate_checks', 'checks'),
            ('candidate_native_fixture', 'native_fixture'), ('source_manifest', 'source_manifest'),
            ('speed_parameters', 'parameters'), ('qualification', 'qualification'),
            ('speed_component', 'speed_component')):
        require(plan.get(key) == refs[name], 'runtime plan binding differs: '+key)
    for key, name in (
            ('runtime_plan', 'runtime_plan'), ('source_manifest', 'source_manifest'),
            ('arm_write_barrier_plan', 'candidate_plan'), ('arm_write_barrier_checks', 'checks'),
            ('arm_write_barrier_native_fixture', 'native_fixture')):
        require(launch.get(key) == refs[name], 'actual launch binding differs: '+key)
    require(launch.get('arm_write_barrier_candidate') is True
            and '--arm-write-barrier-candidate' in launch['argv'], 'candidate launch flag absent')
    require(docs['launch_start'].get('returncode') == 0
            and docs['launch_start']['argv'][-len(launch['argv']):] == launch['argv'],
            'actual launch argv differs from frozen launch')
    require(docs['actual_configuration'].get('arm_write_barrier_candidate') is True,
            'physical worker did not record the explicit candidate')
    for name in ('launch_helper', 'review_helper'):
        path = checked_path(plan[name])
        require(path.parent == W/'.runtime/simulation_resume_r1017', 'unexpected helper location')
        refs[name] = reference(path)
    require(Path(refs['launch_helper']['path']).name == 'launch_r1210b.py'
            and Path(refs['review_helper']['path']).name == 'review_r1214b.py',
            'wrong actual launch/review helper')
    refs['executed_reviewer'] = reference(C/'runtime_review_r1214/reviewer.py')
    require(refs['executed_reviewer']['sha256'] == refs['review_helper']['sha256'],
            'executed review helper differs from frozen helper')
    checks, native = docs['checks'], docs['native_fixture']
    require(checks.get('source_manifest') == refs['source_manifest']
            and checks.get('retained_results') == refs['original_checks']
            and native.get('source_manifest') == refs['source_manifest']
            and native.get('checks') == refs['checks']
            and native.get('original_checks') == refs['original_checks'],
            'checks/constructed native fixture source binding differs')
    require(native.get('kind') == 'constructed_native_arm_handoff_fixture_summary'
            and native.get('physical_steps') == 0
            and native.get('historical_raw_arm_replay') is False
            and native.get('full_task_success') is False,
            'constructed fixture scope must remain explicit')

    review_checks = review.get('checks', {})
    require(isinstance(review_checks, dict), 'malformed review checks')
    failed = sorted(name for name, passed in review_checks.items() if passed is not True)
    required_missing = [row for row in review.get('missing', []) if row.get('required')]
    required_parse_errors = [row for row in review.get('parse_errors', []) if row.get('required')]
    phase_passed = bool(review_checks) and not failed and not required_missing and not required_parse_errors
    phase_passed = bool(phase_passed and review.get('simulation_phase_success') is True
        and review.get('full_task_passed') is True and not review.get('review_error')
        and iso.get('passed') is True and worker.get('finalization_complete') is True
        and not worker.get('finalization_failures'))
    rounds = worker.get('rounds', [])
    round_zero = rounds[0] if rounds and isinstance(rounds[0], dict) else {}
    task_result = worker.get('original_task_result')
    record = dict(schema=1, at_utc_ns=time.time_ns(), user_paused=False,
        work_continues=True, hardware_connected=False, hardware_acceptance=False,
        lift_tested=False, lift_success=None, real_time_performance_accepted=False,
        full_phase_success=phase_passed, simulation_phase_success=phase_passed,
        acceptance_scope='independent supplemental view through actual bilateral loaded closure; excludes lift',
        full_autonomous_grasp_success=None, original_production_success_claimed=False,
        classification=review.get('classification'), review_claimed_phase_success=review.get('simulation_phase_success'),
        actual_complete_task_entry=True, actual_complete_task_entry_count=1,
        run_id=worker.get('run_id'), physical_steps=worker['total_physical_steps'],
        physics_wall_sec=worker.get('physics_wall_sec'),
        simulation_time_sec=round_zero.get('metrics', {}).get('simulated_sec'),
        termination=round_zero.get('termination', marker.get('termination')),
        original_task_result=task_result, worker_reported_success=worker.get('success'),
        worker_finalization_complete=worker.get('finalization_complete'),
        worker_finalization_failures=worker.get('finalization_failures'),
        isolation_passed=iso.get('passed'), failed_review_checks=failed,
        review_checks=review_checks, review_reasons=review.get('reasons', []),
        review_error=review.get('review_error'), required_missing=required_missing,
        required_parse_errors=required_parse_errors, first_failure_evidence=review.get('first_failure_evidence'),
        actual_arm_write_barrier=review.get('arm_write_barrier'),
        constructed_native_fixture=dict(kind=native['kind'], physical_steps=0,
            historical_raw_arm_replay=False, full_task_success=False,
            all_passed=native.get('all_passed'), result=refs['native_fixture']),
        component_checks=dict(all_passed=checks.get('all_passed'), total_cases=checks.get('total_cases'),
            physical_steps=checks.get('physical_steps'), full_task_success=False, result=refs['checks']),
        retained_qualification=dict(reexecuted=False, sources_unchanged=plan.get('qualification_sources_unchanged'),
            result=refs['qualification'], scope='historical R1194 qualification; no new seven-case run'),
        source_validation_delegated_to_sealed_isolation_and_review=True,
        refs=refs, owned_runtime_cleaned=True, resident_display_untouched=review.get('resident_display_untouched'),
        cleanup_performed_by_this_helper=False, pause_latched_by_this_helper=False,
        next=('retain phase result; independently evaluate realtime performance and the finite sensor-record dedup candidate'
              if phase_passed else 'diagnose the recorded first rejection and failed review checks; no automatic retry'),
        helper=reference(Path(__file__)))

    note_paths = {Path('/tmp/r1213_performance_review.md')}
    note_paths.update(p for p in Path('/tmp').glob('r1213*.md')
                      if any(word in p.name.lower() for word in ('chain', 'arm')))
    note_paths.update(Path('/tmp')/name for name in ('r1201_arm_predicate.md', 'r1201_arm_producer.md'))
    note_data = [(p, p.read_bytes()) for p in sorted(note_paths) if p.is_file()]
    # This is the first write-capable step. There is no system-disk fallback.
    storage, binding = _storage(out, 'ssd')
    out.mkdir()
    notes = []
    for source, raw in note_data:
        target = out/source.name
        with target.open('xb') as stream:
            stream.write(raw)
        require(target.read_bytes() == raw, 'copied note differs')
        notes.append(dict(source_path=str(source), source_sha256=hashlib.sha256(raw).hexdigest(),
            saved=reference(target), scope='auxiliary analysis; its own historical/live cutoff remains unchanged'))
    record.update(storage_binding=binding, notes=notes)
    outcome = '独立补视至受载闭合阶段通过' if phase_passed else '独立补视至受载闭合阶段未通过或证据不完整'
    failed_text = '、'.join(failed) if failed else '无；仍以完整复核状态为准'
    message = task_result.get('message') if isinstance(task_result, dict) else task_result
    message = str(message).replace('\n', ' ')
    if len(message) > 700:
        message = message[:700]+'……（完整原结果及首失败证据保存在 PROGRESS.json 和所绑定 worker/review 中）'
    text = ('# R1213 封口进度（继续工作，未暂停）\n\n'
        + outcome+'。本次只保存已封口结果，不执行清理、重试、物理或暂停操作。\n\n'
        + '实际步数：'+str(record['physical_steps'])+'；仿真时间：'+str(record['simulation_time_sec'])
        +' 秒；物理进程 wall：'+str(record['physics_wall_sec'])+' 秒。\n\n'
        + '复核分类：'+str(record['classification'])+'。失败检查：'+failed_text+'。\n\n'
        + '原任务返回：'+message+'\n\n'
        + 'R1208 为构造的 native 双端点交接夹具，0 物理步，非历史 raw ARM 重放，不能代替本轮完整入口结果。'
        + 'R1207c 定向检查共 '+str(checks.get('total_cases'))+' 项；R1194 的 7 项资格为旧结果复用，未新测。\n\n'
        + '冻结绑定：runtime_plan_r1209c、source_manifest_r1207c、checks_r1207c、native_fixture_r1208；'
        + '实际启动 launch_r1210b，实际复核 review_r1214b（输出 runtime_review_r1214）。'
        + '性能/chain/ARM 附件保留各自观测截止范围，不将运行中的分析当最终完整结果。\n\n'
        + '抬升未测试，实时性能和硬件未验收，不宣称原生产完整抓取成功。下一步：'
        + ('独立评估性能及有限同帧归档复用候选。' if phase_passed else '依据原失败证据与复核拒绝项定位，禁止自动重试。')+'\n')
    with (out/'PROGRESS.md').open('x', encoding='utf-8') as stream:
        stream.write(text)
    record['summary'] = reference(out/'PROGRESS.md')
    write_new(out/'PROGRESS.json', record)
    storage.validate(out, expected=binding)
    Path('/tmp/simulation_current_checkpoint_path').write_text(str(out)+'\n')
    print(str(out))


if __name__ == '__main__':
    main()
