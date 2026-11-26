"""Write external, evidence-bound read-only lifecycle findings; no ROS IO."""
import hashlib
import json
from pathlib import Path
import xml.etree.ElementTree as ET

W = Path('/home/zhuyupei/alicia_wa_full/.worktrees/protocol-v3-upgrade')
S = Path('/media/zhuyupei/SanStand/实验记录/Robot-Controller/ros_log/full_latest_frozen_no_skin_20261012T021050Z')
O = S / 'gen10_analysis/handoff_lifecycle_independent'
FILES = [
    'src/alicia_grasp_modes/src/alicia_grasp_modes/station_compute_wait_task.py',
    'src/alicia_grasp_modes/src/alicia_grasp_modes/observe_return_task.py',
    'src/alicia_grasp_modes/scripts/mode_aware_grasp_task.py',
    'src/alicia_flexible_grasp_supervisor/scripts/grasp_task_node.py',
    'src/alicia_grasp_modes/src/alicia_grasp_modes/observe_return_remote.py',
    'src/alicia_grasp_modes/src/alicia_grasp_modes/station_compute_wait_remote.py',
    'src/alicia_grasp_modes/src/alicia_grasp_modes/observe_return_measurement_remote.py',
    'src/alicia_grasp_modes/src/alicia_grasp_modes/observe_return_measurement.py',
    'src/alicia_grasp_modes/scripts/unknown_tabletop_perception.py',
    'src/alicia_grasp_modes/src/alicia_grasp_modes/station_compute_wait_producer.py',
    'src/alicia_grasp_modes/src/alicia_grasp_modes/station_compute_reacquisition.py',
    'src/alicia_grasp_modes/src/alicia_grasp_modes/supplement_measurement_admission.py',
]

def sha(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()

MATRIX = [
    dict(phase='A_before_publish', task='Live three-topic station record; old FAR_FIELD plan is metadata only.',
         remote='Original station scope, worker tickets, source/identity clocks remain active.',
         unknown='Original station/source registration active; real READY or bounded typed pending only.',
         pending='Exact current/proven parent geometry quarantines; false object waits for registered status; plain/foreign pending grants no exception.',
         boundary='Station context, fresh accepted feedback/epoch/config, original contract, original action gate.'),
    dict(phase='B_early_disarm_before_remote_drain', task='Actual baseline clears record, object/status/mask/proven caches before async session publication.',
         remote='Session callback may not have started; old input and worker still run.',
         unknown='No session subscription; old producer remains active.',
         pending='Confirmed hole: old typed geometry falls through to TARGET_GEOMETRY_INVALID; false object also falls through to clear authority.',
         boundary='Repair must preserve exact old-owner evidence without keeping old metric geometry or old motion authority.'),
    dict(phase='C_remote_drain', task='Session ACK wait has original 5-second monotonic cap and checks active/selection/manual/session.',
         remote='Marks paused before acquiring work lock; input callbacks remain live. Actual log changes paused=true to false before work_drain_end, so pause is not a drain receipt.',
         unknown='Still produces old-station READY/pending/fault independently.',
         pending='Messages can arrive in every geometry/object/status permutation. Unpaired false-object evidence must block commit until proven, never count as accepted geometry.',
         boundary='Do not hold task callback/action lock while waiting for another topic; recheck under commit lock after waiting.'),
    dict(phase='D_remote_session_ACK_to_gateway_rebind', task='Gateway metadata admission then validates old bound authority under plan lock before freezing new plan/session.',
         remote='ACK binds selection/session/target/view and confirms worker drain; does not freeze unknown producer.',
         unknown='Old station still active until executing measurement callback succeeds.',
         pending='Remote session ACK is not the producer cutoff. New old-station source messages can still be sent after it.',
         boundary='No revocation may be reset by new freeze; old-authority validation and freeze/rebind must share the plan lock.'),
    dict(phase='E_new_freeze_to_dual_executing_ACK', task='New bound view and local next session; prepare executes existing measurement begin and waits for exact remote+unknown ACKs.',
         remote='Requires paused next session and complete fresh object/mask/READY join; disarms station reference before executing ACK.',
         unknown='Freezes original fresh reference, or bounded exact already-admitted current frame completes true READY; clears station registration before ACK.',
         pending='Protect exact old notifications until both producers have crossed their executing ACK boundary. No ACK may stand in for READY.',
         boundary='Original source <=0.8s, request/lease/digest, original in-flight completion, epoch/pose/config checks unchanged.'),
    dict(phase='F_dual_ACK_to_strict_submit', task='Prepared request/ACK equality and one-use check, original bound-plan gate again under action lock.',
         remote='Executing measurement scope; old station cannot create a new pending receipt.',
         unknown='Executing measurement scope; normal/exception old worker paths consume current lease before publishing old results.',
         pending='Keep bounded historical notification tombstones for messages already queued on other connections. Cutoff is bound to the exact executing request and both validated participant ACKs.',
         boundary='ACK schema has request_id/lease_id/state/request_sha256 but no source cutoff. Task receive ROS time is only an upper bound, not independent identity proof.'),
    dict(phase='G_motion_and_compensation', task='Original strict trajectory, feedback, support, measured endpoint and compensation checks; stop/commit serialized by original plan lock.',
         remote='No contact planning from pending identity.',
         unknown='Executing lease suspends station metric output; real ownership/config/epoch/manual/deadline faults revoke.',
         pending='Old callbacks cannot rearm geometry, reset source stamps or clear a real revocation.',
         boundary='No claim of asynchronous instantaneous hardware stop: original synchronous action/stop lock semantics remain.'),
    dict(phase='H_new_capture_and_next_station', task='Requalifying then matching dual three-source ACKs plus actual final object; new phase and station registration separately required.',
         remote='Matches real producer receipt/object/mask/status; pending cannot qualify.',
         unknown='Three independently measured post-arrival frames, exact source/TF/support/appearance checks; original bounded capture and source age.',
         pending='View-1 history must survive a later view-2->3 handoff without swallowing new-station messages. Keep at most the existing finite view budget; never evict unresolved obligations.',
         boundary='Real new READY/join/registration can create new metric evidence; old handoff tombstones cannot.'),
    dict(phase='I_terminal_exception_timeout_reset', task='Original finally revokes unqualified new measurement and clears prepared state; attempt reset clears all handoff state.',
         remote='True first_loss/target retirement irreversible in selection; negative/expired measurement ACK cannot authorize.',
         unknown='Loss/config/manual/epoch/deadline failure remains unavailable/negative ACK; future callback cannot resurrect it.',
         pending='No new intake or deadline renewal after closure. Repeated publish/ACK/message must preserve all original clocks; completed/failed/stop/selection reset must make histories inert.',
         boundary='A tombstone is only a finite receipt filter; it never permits a physical call or extends planning/capture budgets.'),
]

FINDINGS = [
    dict(id='F1', status='confirmed_actual_failure', text='Early task disarm drops exact pending geometry ownership before remote drain ACK; sealed GEN10 diagnostic TARGET_GEOMETRY_INVALID.'),
    dict(id='F2', status='confirmed_code_path_additional_window', text='Producer unavailable(lose=False) publishes empty mask and false ObjectPose before typed status on independent connections; task disarmed false-object path revokes through original base.'),
    dict(id='F3', status='confirmed_code_path_cutoff_requirement', text='Unknown has no observe_return_session subscriber; successful executing measurement freeze, not remote session ACK, retires its station registration.'),
    dict(id='F4', status='existing_producer_guard_verified', text='After executing ACK, old normal worker and exception worker consult the current measurement lease before publishing old data. Invalid epoch/manual/deadline still retires.'),
    dict(id='F5', status='candidate_race_independently_reproduced_by_root_and_startup', text='False object can arrive after wait returns but before commit lock; one-shot wait then validation returns immediate PENDING. Needs bounded wait-and-recheck in same commit-lock decision loop. Not established by the 32 producer tests.'),
    dict(id='F6', status='lifecycle_requirement_independent_preliminary_8_pass', text='Consecutive view handoffs must preserve finite closed old-owner history, independently bind new station and reject current owner/terminal faults. Preliminary candidate source is not final delivery approval.'),
    dict(id='F7', status='negative_test_requirement', text='Current station remote publishes pending only on non-executable preview plus geometry. Plain pending rich-plan tombstone must keep original revocation; do not broaden reason-string exemptions.'),
    dict(id='F8', status='finite_proof_review_requirement', text='Known parent identity deadline must bound the original notification source/send time too; callback receive time may be later. A retained exact parent is not evidence for arbitrary later notifications.'),
]

FAULTS = [
    ['typed old geometry pending', 'Exact old binding+proven ancestry+finite original notification+retirement cutoff only; no new geometry.'],
    ['false object + empty mask', 'Source-bound pending status join required; unresolved blocks commit; untyped/foreign/contradictory status fails closed.'],
    ['preview pending', 'Diagnostic cache only; never physical authority.'],
    ['invalid rich plan / true geometry loss', 'Original revocation remains; ordinary string cannot authorize isolation.'],
    ['target_lost / first_loss / track drift / support contradiction', 'Do not filter as pending; original retirement/latch and original action-boundary checks remain.'],
    ['stop / manual / selection', 'Ownership invalid, no later rebind or strict commit; stop keeps original lock ordering.'],
    ['control epoch / accepted feedback / out-and-back pose / config', 'Original station and measurement positive checks apply; no restoration by later old receipt.'],
    ['source .8 / station identity 5s / phase / session / capture / monotonic', 'Distinct deadlines; none reset by publish/ACK/pending/repeated attempts. Retained notification filter does not extend measurement life.'],
    ['exception / missing ACK / unmatched object / capacity overflow', 'Bounded fail-closed wait or terminal rejection; no physical submission and no proof eviction to make progress.'],
]

def main():
    O.mkdir(parents=True, exist_ok=True)
    (O/'consumers_snapshot.log').write_bytes((S/'gen9_fix_compute_deployment/consumers.log').read_bytes())
    tests = ET.parse(O/'producer_pytest.xml').getroot()
    cases = tests.findall('.//testcase')
    assert len(cases) == 32 and all(not any(c.find(x) is not None for x in ('failure','error','skipped')) for c in cases)
    evidence = [
        S/'verification/gen9_ready_for_gen10_release_manifest.json',
        S/'gen10_analysis/authority_revocation_independent/closed_events.json',
        O/'consumers_snapshot.log',
        O/'producer_pytest.xml', O/'producer_pytest.log', O/'producer_tests_receipt.json',
        O/'history_candidate_preliminary.xml', O/'history_candidate_preliminary.log',
        O/'history_candidate_preliminary_imports.json',
    ]
    report = dict(schema=1, review_kind='independent_read_only_lifecycle_analysis',
        candidate_approved=False, candidate_delivery_sha256=None,
        scope='GEN10 full task/remote/unknown supplemental handoff; no ROS IO or actual code edits',
        actual_source_sha256={f:sha(W/f) for f in FILES},
        evidence={str(p.relative_to(S)):sha(p) for p in evidence},
        callback_timing_matrix=MATRIX, findings=FINDINGS, fault_matrix=FAULTS,
        producer_tests=dict(passed=32, failed=0, new_cases=4, existing_cases=28,
            limitation='Real producer process with inert inputs/clock; not full handoff or live deadline guarantee.'),
        preliminary_history_tests=dict(passed=8, failed=0,
            limitation='Real task MRO registration/rebind/freeze/callbacks; session and already-covered ACK transport inert. Final candidate will be tested again after source freezes.'),
        preserved_limits=['source <=0.8 seconds','station identity <=5 seconds','original phase/session/capture deadlines',
            'original callback/action lock semantics','all original path/geometry/support/feedback gates'],
        no_hardware_actions=True, production_modified=False)
    (O/'lifecycle_analysis.json').write_text(json.dumps(report,indent=2,ensure_ascii=False)+'\n')
    lines=['# GEN10 补视交接生命周期独立审计','',
        '本报告是实际代码的只读生命周期分析，不是候选部署许可或实机成功结论。GEN10 已失败封口；本次没有调用 ROS 或运动服务，也未修改实际生产代码。','',
        '已定位三类相互独立的交接缺口：提前 disarm 丢失旧 geometry 身份；false-object/status 跨连接配对义务丢失；把 remote session ACK 误当作 unknown producer 退休边界。候选等待返回到提交锁之间的插入竞态也必须单独闭合。','',
        '|阶段|task|remote / unknown|pending 与提交规则|','|---|---|---|---|']
    for row in MATRIX:
        lines.append('|'+row['phase']+'|'+row['task']+'|'+row['remote']+' '+row['unknown']+'|'+row['pending']+' '+row['boundary']+'|')
    lines += ['', '## 非例外故障与有限期', '', '|消息/事件|要求|', '|---|---|']
    lines += ['|'+'|'.join(row)+'|' for row in FAULTS]
    lines += ['', '## 独立证据与限制','',
        'producer 32/32 通过：新增 4 项在新 executing ACK 后让旧真实 process 抛异常，当前租约有效时不发布旧对象、不产生 first_loss；epoch/manual/deadline 失效仍负 ACK 并退休。其余 28 项保留原 GEN5 exact READY → freeze → 后继三帧 qualification 验证。', '',
        '跨视角历史 8/8 初步通过，验证真实 task MRO 的两个站注册、重绑、freeze 与旧通知/当前故障隔离；该组用惰性的 session/ACK transport，仅测生命周期，不能证明 dual ACK 准入或运动。源码尚未最终冻结，候选整链 review 另封。', '',
        'GEN10 日志显示 remote paused_written=true、work_drain_end=false；因此 pause 标志不是“所有旧回调已排空”的证据。unknown 仅在 executing 请求通过原 fresh-reference / exact-current-completion 检查后清 station registration，再 ACK。测量 ACK 无发送 timestamp/source cutoff，只有 request_id、lease_id、state、request_sha256 和 participant；task 接收时间只是上界，身份仍依赖精确旧合同和原有期限。', '',
        '当前 invalid rich plan 保留原撤销规则；station pending 原实现只发布非执行 preview 与带合同的 geometry。Stop 与同步提交沿原锁顺序线性化，本报告不承诺正在执行的同步调用可被无延迟打断。', '',
        '所有证据 SHA、实际 12 个生命周期源文件 SHA、矩阵与候选待验项目见同目录 lifecycle_analysis.json。32 项 producer 通过不能代替完整异步链路通过，更不能写成抓取成功。','']
    (O/'lifecycle_analysis.md').write_text('\n'.join(lines))
    print(json.dumps({p.name:sha(p) for p in (O/'lifecycle_analysis.json',O/'lifecycle_analysis.md')},indent=2))

if __name__ == '__main__': main()
