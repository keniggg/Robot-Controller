"""Host-only triage of eleven sealed historical production records.

Reads small metadata, retained audits and existing component replay summaries.
Never reads bags, devices, temperature fields or starts/stops a service. Only
main() creates the new verified SSD report; production and SV stay unchanged.
"""
import hashlib
import json
from pathlib import Path
import sys

W = Path('/home/zhuyupei/alicia_wa_full/.worktrees/protocol-v3-upgrade')
sys.path.insert(0, str(W))
from simulation_validation.evidence import reference, write_new
from simulation_validation.isolation import _storage

ROOT = Path('/home/zhuyupei/ssd_data/实验记录/Robot-Controller')
C = ROOT/'maintenance/simulation_supplement_completion_20261109T041430Z'
S = ROOT/'maintenance/simulation_validation_20261104_r1'
R27 = ROOT/'maintenance/r27_observation_planning_20261102'
OUT = C/'historical_production_triage_r1380'
SOURCE_SHA = 'c3bf21b50a7838d91fdc066d2034f16be76b0081a306f042074095e8f5613d3a'
IDS = (
    '20261029T033913.302916Z_81c699c9706745b299a8845eb4b06249',
    '20261030T071250.403396Z_9c07775f8e6744238c694dbf308fd34a',
    '20261103T025529.161826Z_54359984afd84f80bec797100fda061a',
    '20261103T071544.996136Z_43e3869f5f654e71aadc84817e74c7c0',
    '20261103T093538.728111Z_5d0e988cd88d459287fa0a851ce3971b',
    '20261103T110315.516270Z_c9c83e47f15049b29f592b15535f2165',
    '20261104T012909.414733Z_571ce921c50141b1b6edc89db9c0b2f8',
    '20261104T023355.643112Z_4520b3677cbb4508abf5aea2bbd6ee04',
    '20261104T024601.296446Z_8d6672c5665c4ce7bc946ad909ece3b3',
    '20261104T032730.948401Z_007a3063b8dd42359d3c4f57fda8126c',
    '20261104T100418.066082Z_abee2fde8ef64cd8b53c5742201d79ce',
)
RELEASE_SHAS = (
    '4b37199062cde4a0b5aa8b0caec2eaf1dd34d70f44b8c623b1894bb6ea2e9586',
    '71e79ddb69b169fea1506e263289e8d1de6858966e11c4fa80ed24886c7d7d52',
    '9e483c892acfa1b9361a74873e90c972e7be0bfdb634f105b2b25fffaa92449a',
    '87bdf16a65d8bb289bdad314ddb9a1b381456fcd0af92137e17c1f918ce7b34d',
    '0d1689551d7434716b38079083582b868409a03bb3e14c9fd16c7cf2488ca17c',
    '88587f88fe96dcca1f6dd186666b68bfcab27e2a76a4196d7bd47abfbe00d9ad',
    'd890be75568b450b352fca5ff46defa3005a994118f642a6f1156399a5ab9ea2',
    'd890be75568b450b352fca5ff46defa3005a994118f642a6f1156399a5ab9ea2',
    'd890be75568b450b352fca5ff46defa3005a994118f642a6f1156399a5ab9ea2',
    '32b201c92e620248f86609143a60cf9b68e7ca309a94b5b3c0bb74a224bdc0e3',
    'f50e2742ff9d73b158eb4e92677f57df8d3a58e7dd427e4c68e427575a62ea53',
)
READS = {}


def require(ok, message):
    if not ok:
        raise ValueError(message)


def read(path, expected=None, text=False):
    path = Path(path)
    require(path.is_file() and path.resolve(strict=True) == path.absolute(), 'missing/noncanonical evidence: '+str(path))
    require(path.suffix not in ('.bag', '.bz2', '.gz', '.zip', '.tar'), 'raw recordings/archives not read by triage')
    st = path.stat()
    require(st.st_size <= 8*1024*1024, 'small bounded retained evidence required')
    raw = path.read_bytes()
    end = path.stat()
    ident = (st.st_dev, st.st_ino, st.st_size, st.st_mtime_ns)
    require(ident == (end.st_dev, end.st_ino, end.st_size, end.st_mtime_ns), 'input changed while reading')
    sha = hashlib.sha256(raw).hexdigest()
    require(expected is None or expected == sha, 'retained evidence SHA mismatch: '+str(path))
    READS[str(path)] = (ident, sha)
    return (raw.decode('utf-8') if text else json.loads(raw)), dict(path=str(path), sha256=sha)


def first_line(path, token):
    return next((i for i, s in enumerate(Path(path).read_text().splitlines(), 1) if token in s), None)


def text_evidence(path, numbers):
    value, ref = read(path, text=True)
    lines = value.splitlines()
    require(all(0 < n <= len(lines) for n in numbers), 'document evidence line missing')
    return dict(reference=ref, lines={str(n): lines[n-1] for n in numbers},
                evidence_kind='previous saved source-bound analysis; no new bag reread')


def compact_reason(reason):
    # The complete original field remains byte-bound in its source artifact.
    # Avoid copying three enormous JSON-in-message dumps into a new report.
    return dict(verbatim_preview=reason[:240], full_character_count=len(reason),
                full_utf8_sha256=hashlib.sha256(reason.encode('utf-8')).hexdigest(),
                full_original_preserved_by_source_reference=True)


def component_evidence():
    comp, comp_ref = read(S/'component_acceptance_r1.json',
        'fce2fe1f7d78be45f54d74aa11301b4821289e5195ac11308f1e2b875e66766c')
    require(comp['recorded_component_acceptance_passed'] is True
            and comp['full_phase_one_terminal_failure_replay_complete'] is False
            and comp['full_task_state_machine_executed'] is False
            and comp['mujoco_mj_step_executed'] is False, 'component scope changed')
    refs = {}
    for name, sha in [('batch_r1', 'c089ddb242b580711ebb9faa4580bb34a354b8d6675f850f083274b51a8f8a76'),
                      ('batch_r2', '2a4aa7447339d28e6efa3eb1f3bac123d4998972f017782dba312e8824118ea0')]:
        value, ref = read(S/name/'result.json', sha)
        require(value['recorded_input_acceptance_passed'] is True
                and value['mujoco_mj_step_executed'] is False, 'component batch scope changed')
        refs[name] = ref
    return dict(reference=comp_ref, batches=refs, recorded_component_acceptance_passed=True,
        full_phase_one_terminal_failure_replay_complete=False,
        full_task_state_machine_executed=False, new_reexecution_claimed=False,
        scope=comp['scope'])


def retained_audits(record, minimum):
    entries = []
    paths = sorted((record/'keyframes_audits').glob('*.json'))
    require(1 <= len(paths) <= 8, 'unexpected retained audit count')
    for path in paths:
        audit, ref = read(path, expected=path.stem)
        stamp = audit.get('snapshot_stamp_ns', 0)
        inside = type(stamp) is int and stamp >= minimum
        obs = audit.get('observe_return') or {}
        failure = audit.get('diagnostic_observation_failure') or {}
        entries.append(dict(reference=ref, original_snapshot_stamp_ns=stamp,
            current_record_source_window=inside,
            older_latched_audit_excluded_from_current_motion_inference=not inside,
            request_id=audit.get('request_id'), plan_id=audit.get('plan_id'),
            planning_origin=audit.get('planning_origin'), outcome=audit.get('outcome'),
            observation_motion_performed=audit.get('observation_motion_performed'),
            observe_return={key: obs[key] for key in ('phase', 'trigger_code', 'origin_plan_id',
                'view_plan_id', 'qualified_source_stamps_ns', 'measurement_receipt_sha256',
                'fused_source_stamps_ns', 'view_index') if key in obs},
            diagnostic_observation_failure={key: failure[key] for key in
                ('failure_code', 'reason', 'reachable') if key in failure},
            selected_lines={key: first_line(path, '"'+key+'":') for key in
                ('observation_motion_performed', 'planning_origin', 'qualified_source_stamps_ns')
                if first_line(path, '"'+key+'":') is not None}))
    return entries


def analyze(index, docs):
    number = index+1
    record = ROOT/'grasp_records'/IDS[index]
    values, refs = {}, {}
    for name in ('result_summary.json', 'command_result.json', 'recorder_outcome.json', 'manifest.json', 'authorization.json'):
        values[name], refs[name] = read(record/name)
    summary, cmd, recorder, manifest, auth = (values[k] for k in
        ('result_summary.json', 'command_result.json', 'recorder_outcome.json', 'manifest.json', 'authorization.json'))
    require(summary['record_id'] == manifest['record_id'] == IDS[index], 'historical record identity differs')
    require(summary['state'] == manifest['state'] == 'complete'
            and summary['result'] == cmd['result'] == manifest['result'] == 'failure', 'sealed historical failure classification differs')
    require(cmd['runner_finished'] is True and recorder['bag_closed'] is True
            and recorder['interrupted'] is False, 'historical writer closure not established')
    require(summary['failure_reason'] == cmd['failure_reason'] == manifest['failure_reason'], 'original terminal fields disagree')
    require(auth['manual_return_verified'] is True and auth['physical_grasp_verified'] is False,
            'historical outcome/return conflicts')
    release_ref = auth['source_manifest']
    require(release_ref['sha256'] == RELEASE_SHAS[index], 'historical authorized release binding differs')
    _, verified_release = read(release_ref['path'], expected=release_ref['sha256'])
    runner, runner_ref = read(record/'runner.log', text=True)
    lines = runner.splitlines()
    relevant = {str(i): line[:420] for i, line in enumerate(lines, 1)
                if any(word in line for word in ('GRASP_START_CALL', 'GRASP_RESULT', 'NO_FRESH_MODE_PREVIEW'))}
    audits = retained_audits(record, recorder['minimum_stamp_ns'])
    replay, replay_ref = read(S/'batch_r1'/('case_%02d'%number)/'case_result.json')
    first, first_ref = read(S/'batch_r1'/('case_%02d'%number)/'historical_first_failure.json')
    second, second_ref = read(S/'batch_r2'/('case_%02d'%number)/'historical_first_failure.json')
    require(replay['record_id'] == IDS[index] and replay['historical_first_failure'] == first == second,
            'cross-process original first-failure binding differs')
    original = dict(result=summary['result'], result_summary=refs['result_summary.json'],
        failure_reason_field='/failure_reason', failure_reason=compact_reason(summary['failure_reason']),
        first_recorded_failure=compact_reason(first.get('reason', '')),
        first_recorded_failure_kind=first.get('kind'), first_recorded_failure_stage=first.get('stage'),
        first_failure_source_stamp_ns=first.get('source_stamp_ns'),
        first_failure_bag_receive_ns=first.get('bag_receive_ns'),
        original_missing_reason=first.get('missing_reason'),
        root_cause_proven_by_state_message=first.get('root_cause_proven_by_state_message'),
        first_failure_evidence=dict(batch1=first_ref, batch2=second_ref, case_result=replay_ref),
        unchanged=True)
    motion = dict(task_active_seen=recorder['active_seen'],
        task_start_call_present=any('GRASP_START_CALL' in line for line in lines),
        arm_goal_count=None, hand_goal_count=None,
        near_field_motion_executed=False, descent_executed=False, closure_executed=False,
        physical_grasp_verified=False, unrelated_manual_motion_not_assessed=True)
    group = stage = cause = basis = ''
    caveats = []
    if number in (1, 3, 5, 8):
        reserve = [a for a in audits if a['current_record_source_window']
                   and (a.get('outcome') or {}).get('code') == 'OBSERVATION_SOURCE_RESERVE_REACHED']
        require(reserve and recorder['active_seen'] is False and not motion['task_start_call_present'],
                'pre-start/source reserve evidence missing')
        group = 'observation_search_incomplete_before_task_start'
        stage = '当前视图接触候选被拒后，进入补视搜索；未得到新执行预览，未启动抓取任务'
        cause = 'OBSERVATION_SOURCE_RESERVE_REACHED / OBSERVATION_SEARCH_INCOMPLETE；最终NO_FRESH_MODE_PREVIEW'
        basis = 'current-record retained observation audit plus runner/recorder agreement'
        motion['autonomous_task_motion_submitted'] = False
        if number == 8:
            motion.update(arm_goal_count=0, hand_goal_count=0)
        caveats.append('只检查了有限部分视角；不得称全部视角不可达。active_seen=false不代表现场从未手动运动。')
    elif number in (2, 6, 9):
        observed = [a for a in audits if a['current_record_source_window']
                    and a['observation_motion_performed'] is True
                    and len(a['observe_return'].get('qualified_source_stamps_ns', [])) == 3]
        require(observed, 'missing bound actual-view qualification audit')
        detail = json.loads(summary['failure_reason'].split('6D near-field pregrasp failed: ', 1)[1])
        require(detail['complete_execution_path_checked'] is True and detail['hardware_response_verified'] is False,
                'pregrasp planning/execution distinction changed')
        exact = {2: 'PHYSICAL_LEASE_SOURCE_STALE', 6: 'PHYSICAL_TRANSACTION_TIMING_INVALID',
                 9: 'PHYSICAL_ACTION_START_OR_DEADLINE_INVALID'}[number]
        require(exact in detail['reason'], 'pregrasp original reason differs')
        group = 'real_transaction_source_or_timing_handoff'
        stage = '补视及三帧测量资格通过；近场预抓取完整路径检查通过，执行提交前被拒'
        cause = exact
        basis = 'original structured pregrasp rejection plus bound measured-view audit'
        motion['supplemental_observation_completed'] = True
        if number in (6, 9):
            motion.update(arm_goal_count=1, hand_goal_count=0)
        original['pregrasp_detail'] = {key: detail.get(key) for key in
            ('plan_id', 'code', 'reason', 'execution_timing', 'complete_execution_path_checked', 'hardware_response_verified')}
        receipts = detail.get('physical_reference_episode', {}).get('transaction_receipts', [])
        original['pregrasp_transaction_receipts'] = [{k: r.get(k) for k in
            ('endpoint', 'operation', 'request_sequence', 'success', 'code')} for r in receipts]
        if number == 6:
            cause += '；历史配置timeout=4s与原timeout≤3s合同冲突，后续已改回2s'
            caveats.append('这是已修配置问题；不重复把4秒配置作为当前未修故障，近场真实提交仍需另证。')
        elif number == 9:
            caveats.append('整体执行尚余1097.994s；future-start余量消耗为当时推断，缺少exact guard操作数，不能写作已证根因。')
    elif number == 4:
        group = 'contact_stability_prevalidation_then_station_deadline'
        stage = '唯一补视轨迹完成并稳定；近场保持静止，未下降或闭合'
        cause = '7个唯一闭合预验证在2mm位移门被拒，最后180.0896s站位期限耗尽'
        basis = 'saved source-bound full-recording analysis in r4 lines11–17'
        motion.update(arm_goal_count=1, hand_goal_count=0, supplemental_observation_completed=True)
        caveats.append('原TARGET_LOST终局保留；634帧仍跟踪目标，不能倒因为此前持续视觉丢失。')
    elif number == 7:
        group = 'supplemental_view_measurement_qualification_handoff'
        stage = '38.068秒观察轨迹成功；测量资格未完成，未进入近场动作'
        cause = 'OBSERVATION_MEASUREMENT_QUALIFICATION_TIMEOUT: pending=unknown,remote'
        basis = 'original terminal and saved bag-analysis summary in trace index line43'
        motion.update(arm_goal_count=1, hand_goal_count=0, supplemental_observation_completed=True,
                      measurement_qualified=False)
        caveats.append('23帧原外观审计未匹配；不能只增大时限便宣称修复资格交接。')
    elif number == 10:
        group = 'contact_evidence_codec_exception_misclassified_unreachable'
        stage = '3秒bootstrap及42.918898063秒补视成功；再感知后近场检查异常，未提交近场动作'
        cause = '完整绑定的6个候选重现contact证据压缩载荷超限；原NO_REACHABLE不构成全部不可达证明'
        basis = 'saved source-bound codec reproduction r13 lines5–19 plus three-frame qualified audit'
        motion.update(arm_goal_count=2, hand_goal_count=0, supplemental_observation_completed=True,
                      measurement_qualified=True)
        caveats.append('14/16局部IK有解；仅6个候选可精确重现，另外10份不虚构。codec与异常分类已有后续修复，但不等于历史任务成功。')
    elif number == 11:
        group = 'actuation_bootstrap_directional_prefix_qualification'
        stage = '已有补视计划，动作确认bootstrap前缀资格被拒；尚未进入近场或codec'
        cause = 'ACTUATION_BOOTSTRAP_FAILED: observation prefix has insufficient directional command delta'
        basis = 'original first recorded state failure and saved r13 line43'
        motion.update(supplemental_observation_completed=False, measurement_qualified=False)
        caveats.append('完整arm/hand goal数当时仍待审；两者保持null，不由失败码猜为0。')
    require(group and stage and cause, 'unclassified declared case')
    return dict(case_id='case_%02d'%number, record_id=IDS[index], metadata_references=refs,
        authorized_source_release=verified_release, authorized_source_release_exact_bytes_verified=True,
        runtime_revision_reference=auth.get('runtime_revision'), manual_return_verified=True,
        recorder_closed=True, recorder_observation_rgbd_pair_count=recorder['observation_rgbd_pair_count'],
        original_terminal=original,
        analysis=dict(group=group, earliest_stopping_mechanism=cause, reached_stage=stage,
            evidence_basis=basis, original_terminal_not_overwritten=True,
            historical_root_cause_fully_reexecuted_by_this_report=False, caveats=caveats),
        actual_motion=motion, runner=dict(reference=runner_ref, relevant_lines=relevant),
        audits=audits, documentation_evidence_keys={4: ['r4'], 6: ['r8', 'r9'], 7: ['index', 'r9'],
            8: ['index'], 9: ['index', 'r11'], 10: ['index', 'r13'], 11: ['r13']}.get(number, []))


def priorities():
    return [
        dict(rank=0, category='already_corrected_do_not_repeat',
            items=['历史4秒控制同步timeout已回到2秒；不扩大gateway原合同上限。',
                   'R3 contact证据无损codec与检查异常分类已有后续验证；继承精确版本证据，不把历史NO_REACHABLE改成成功。']),
        dict(rank=1, category='unproven_supplemental_measurement_handoff', cases=['case_07'],
            finite_next_evidence='冻结到达视角反馈和原帧/来源序号，逐项检查unknown、remote资格所需回执及23帧审计未匹配原因；保留真实期限。'),
        dict(rank=1, category='unproven_real_transaction_source_and_start_timing', cases=['case_02', 'case_09'],
            finite_next_evidence='在隔离记录回放中保留真实来源戳和PREPARE/COMMIT/ARM/start顺序，记录exact guard操作数；不足证据保持推断，不伪造新鲜反馈或延长lease。'),
        dict(rank=1, category='unproven_directional_bootstrap_prefix', cases=['case_11'],
            finite_next_evidence='固定控制器参考与实测起点，重放同条检查过的观测曲线前缀及反例；保持实际方向性增量和连续路径界限，不能伪造CONFIRMED。'),
        dict(rank=2, category='observation_search_and_contact_stability', cases=['case_01', 'case_03', 'case_04', 'case_05', 'case_08'],
            finite_next_evidence='区分来源保留期限、检查预算、未完成视角与已证明不可达；稳定性案例固定接触条件核验位移原因，不将终局TARGET_LOST当作根因。'),
    ]


def markdown(report):
    lines = ['# 11份历史真机失败记录：只读分阶段审计', '',
        '本报告不改变原失败结果，不读取bag或温度字段，不启动真机或修改生产源码。', '',
        'S阶段一组件回放已通过；完整阶段一首次失败链重执行仍为False。仿真9项候选只能作机制关联，未证明历史真机问题已修复。', '',
        '| 用例 / UTC记录 | 原始终局摘要 | 分析首因与已达到阶段 | arm / hand数量 |',
        '|---|---|---|---|']
    for case in report['cases']:
        reason = case['original_terminal']['failure_reason']['verbatim_preview'].replace('|', '\\|').replace('\n', ' ')
        if '6D near-field pregrasp failed:' in reason:
            reason = case['original_terminal']['pregrasp_detail']['reason']
        motion = case['actual_motion']
        counts = ' / '.join('未知' if motion[k] is None else str(motion[k]) for k in ('arm_goal_count', 'hand_goal_count'))
        analysis = case['analysis']
        lines.append('| '+case['case_id']+' '+case['record_id'].split('_')[0]+' | '+reason+' | '
            +analysis['earliest_stopping_mechanism']+'；'+analysis['reached_stage']+' | '+counts+' |')
    lines += ['', '四例未获新预览并不证明所有补视姿态不可达。TARGET_LOST和NO_REACHABLE均保留原文，与分析首因分开。未知动作数保留未知；此处数量只在已有录制审计明确时采用。', '',
              '## 优先级', '']
    for item in report['priorities']:
        lines.append('- '+str(item['rank'])+'：'+item['category']+' — '
                     +(item.get('finite_next_evidence') or '；'.join(item['items'])))
    lines += ['', '## 精确回溯', '',
              'results.json保留每份小结果、授权release、历史组件批次、关键审计、文档的绝对路径与SHA256，并保留原始终局字段位置/完整字符串SHA。', '',
              '原始全bag未读取；归档、回溯库、云端及SanStand未操作。没有将当时的软件验证、仿真通过或人工判断改写为真实抓取成功。', '']
    return '\n'.join(lines)


def main():
    _, source_ref = read(C/'source_manifest_r1341.json', SOURCE_SHA)
    component = component_evidence()
    docs = {
        'r4': text_evidence(R27/'问题与修复进度_r4.md', [9, 11, 13, 15, 17]),
        'r8': text_evidence(R27/'问题与修复进度_r8.md', [23, 25, 27]),
        'r9': text_evidence(R27/'问题与修复进度_r9.md', [7, 9]),
        'r11': text_evidence(R27/'问题与修复进度_r11.md', [11, 21, 23, 25, 27, 29]),
        'r13': text_evidence(R27/'问题与修复进度_r13.md', [5, 7, 9, 15, 19, 43]),
        'index': text_evidence(ROOT/'文档/问题回溯索引.md', [43, 59, 60, 61, 73, 74, 75, 87]),
    }
    cases = [analyze(i, docs) for i in range(len(IDS))]
    require(len(cases) == len({x['record_id'] for x in cases}) == 11, 'historical cohort incomplete/duplicated')
    _, simulation_batch_ref = read(C/'batch_summary_r1375/BATCH_SUMMARY.json')
    for path, (ident, sha) in READS.items():
        p = Path(path); st = p.stat()
        require(ident == (st.st_dev, st.st_ino, st.st_size, st.st_mtime_ns)
                and reference(p)['sha256'] == sha, 'evidence changed before sealing: '+path)
    report = dict(schema=1, kind='historical_production_first_failure_readonly_triage',
        helper=reference(__file__), source_manifest=source_ref,
        declared_record_ids=list(IDS), distinct_record_count=11, cases=cases,
        original_historical_results=dict(failure=11, success=0, unknown_reclassified=0),
        previous_component_acceptance=component,
        phase1_terminal_failure_replay_complete=False,
        current_script_reexecutes_original_planning_or_execution=False,
        source_release_bytes_verified_for_all_records=True,
        documentation_evidence=docs, priorities=priorities(),
        simulation_relation=dict(source_manifest=source_ref, batch_summary=simulation_batch_ref,
            nine_isolated_candidates_mechanism_association_only=True,
            original_hardware_failures_claimed_repaired=False,
            new_hardware_motion_or_feedback_inferred=False,
            simulation_clock_speed_or_virtual_feedback_not_transferred_to_production=True),
        scope=dict(raw_bags_read=False, temperature_fields_accessed=False, hardware_access=False,
            production_source_modified=False, simulation_source_modified=False, service_control=False,
            SanStand_access=False, cloud_access=False, historical_records_modified=False),
        evidence_references=[dict(path=path, sha256=sha) for path, (_, sha) in sorted(READS.items())])
    storage, binding = _storage(OUT, 'ssd')
    OUT.mkdir()
    report['storage_binding'] = binding
    result_ref = write_new(OUT/'results.json', report)
    # Markdown uses the same exclusive creation/readback convention as write_new,
    # rather than placing a JSON-quoted string in a .md file.
    raw = markdown(report).encode('utf-8')
    with (OUT/'SUMMARY.md').open('xb') as stream:
        stream.write(raw)
    require((OUT/'SUMMARY.md').read_bytes() == raw, 'Markdown readback differs')
    summary_ref = reference(OUT/'SUMMARY.md')
    storage.validate(OUT, expected=binding)
    print(json.dumps(dict(results=result_ref, summary=summary_ref, records=11,
        prior_component_passed=True, phase1_complete=False,
        hardware_failures_claimed_repaired=False), ensure_ascii=False, allow_nan=False))


if __name__ == '__main__':
    main()
