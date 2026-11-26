#!/usr/bin/env python3
"""Emit an evidence-linked offline review; never imports rospy or robot code."""
import hashlib
import json
from pathlib import Path

W = Path('/home/zhuyupei/alicia_wa_full/.worktrees/protocol-v3-upgrade')
S = Path('/media/zhuyupei/SanStand/实验记录/Robot-Controller/ros_log/full_latest_frozen_no_skin_20261012T021050Z')
R = S.parents[1] / 'grasp_records/20261012T112501.434384Z_ec184365e63145858bb80bea45a03b94'
OUT = S / 'gen8_analysis'

def sha(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()

def evidence(path):
    return dict(path=str(path), sha256=sha(path), bytes=path.stat().st_size)

source_paths = [
    '.runtime/prewarm_mode_grasp_runner_20261012.py',
    '.runtime/run_reboot_realigned_grasp_20261010.py',
    'src/alicia_grasp_modes/scripts/mode_aware_grasp_runner.py',
    'src/alicia_grasp_modes/src/alicia_grasp_modes/unknown_pending_identity.py',
    'src/alicia_grasp_modes/src/alicia_grasp_modes/observe_return_task.py',
    'src/alicia_grasp_modes/src/alicia_grasp_modes/observe_return_remote.py',
    'src/alicia_grasp_modes/src/alicia_grasp_modes/supplement_measurement_admission.py',
    'src/alicia_flexible_grasp_supervisor/scripts/remote_grasp6d_node.py',
    'src/alicia_flexible_grasp_supervisor/src/alicia_flexible_grasp/robot/moveit_planner.py',
    'src/alicia_flexible_grasp_supervisor/src/alicia_flexible_grasp/robot/observe_return_gateway.py',
    'src/alicia_flexible_grasp_supervisor/src/alicia_flexible_grasp/robot/contact_pregrasp_gateway.py',
]
inputs = [S/'gen6_analysis/initial_template_admission_cause.json',
          S/'gen7_analysis/precheck_timing_independent_review.json',
          S/'gen8_analysis/handoff_acceptance_scope.json',
          S/'gen8_analysis/trial_yield_and_view_review.json',
          S/'gen8_analysis/second_view_core_trace.txt', R/'manifest.json',
          W/'src/alicia_grasp_modes/tests/fixtures/gen9_silhouette_coverage.json']
for name in ('0a9a8a8ceb69dadfbaf3e5ab4e9cc855cdfdbd16b4dcb49773b0b5e789cad953.json',
             'f63fa4e3e56483b3f6c79f3b3ddbc11c887b1b4d6de3386f17fcc0db2a37c8c6.json'):
    inputs.append(R/'keyframes_audits'/name)
task_rows = []
for line in (S/'gen8_watch/station_compute_8_1791804251839341105.jsonl').open():
    row = json.loads(line)
    if row['kind'] == 'task':
        task_rows.append({k: row[k] for k in ('source_stamp_ns', 'received_ros_ns',
            'received_monotonic_sec', 'state', 'active', 'message')})
budget = [
    dict(stage='prewarm_and_selection', clock='monotonic',
        limits='helper readiness/release 30 s; selection commit wait 8 s',
        condition='READY imports only; committed exact selection consumed once; EOF before release cannot run',
        evidence='GEN6 source expired at 0.896579742 s against unchanged 0.8 s; GEN8 startup reached first preview'),
    dict(stage='initial_identity_and_preview', clock='ROS source age; monotonic wait',
        limits='initial acquired RGB template freshness 0.8 s; runner preview 300 s, authority 60 s',
        condition='fresh later tracked source cannot replace expired original acquired template; preview wait confers no motion authority'),
    dict(stage='outer_observe_return_session', clock='ROS absolute deadline and gateway monotonic deadline',
        limits='recorded 600 s, at most 2 observation views',
        condition='one origin/selection/epoch/session; child transitions cannot renew outer deadline'),
    dict(stage='first_view_measurement', clock='ROS capture cutoff + monotonic mapped remaining time',
        limits='dual ACK wait <=5 s and remaining session; requalification default 3 s',
        condition='exact executing lease; both consumers report identical 3 fresh post-arrival source stamps',
        observed_sources_ns=[1791804370410072803,1791804370542031526,1791804370742112159]),
    dict(stage='station_contact', clock='absolute ROS phase + guarded per-candidate monotonic work',
        limits='recorded phase 90 s; original contact compute limits unchanged',
        observed_start_ns=1791804371361276388, observed_deadline_ns=1791804461361276626,
        condition='original phase ID/epoch and current ticket required; same-phase reentry cannot renew phase'),
    dict(stage='contact_yield', clock='ROS child deadline and monotonic child deadline',
        limits='min(start+30 s, original_phase_deadline-2 s publication reserve)',
        observed_start_ns=1791804385925980329, observed_yield_ns=1791804397443004608,
        observed_child_deadline_ns=1791804415925980329,
        condition='two distinct completed original families plus actual grasp collision receipt; safe incumbent wins; fallback once under original phase',
        limitation='GEN8 attempted=completed=2 does not exercise GEN7 early local rejection count fix'),
    dict(stage='supplement_request', clock='old phase ROS cutoff at handoff, unchanged session cutoff thereafter',
        limits='max views 2; old contact child budget does not become a fresh view authority',
        observed_transition_ns=1791804397934162378,
        condition='yield digest, phase, selection, epoch, exact session and measured opportunity validated; contact computation retired before new view planning'),
    dict(stage='view_proposals_and_strict_search', clock='separate monotonic start-new-work budgets plus ROS source reserve',
        limits='FK proposals 2 s; endpoint IK hints 3 s/96 queries; tilt strict work 3 s/6 starts; post-qualified-incumbent comparison 8 s',
        condition='budgets are different scopes, not one summed allowance; no post-incumbent window without fully qualified path; in-flight service retains original timeout',
        observed='106 endpoint-safe poses; 4 strict checks consumed 3.313293 s; 102 unchecked; no incumbent',
        reachability='no valid goal sampled before TIMED_OUT; not proof of mathematical or collision-free unreachability'),
    dict(stage='supplement_admission', clock='ROS min(frame completion, session, phase); monotonic min(completion, registration)',
        limits='no deadline renewal on repeated request; existing frame completion only',
        condition='fresh READY/source and exact previous qualified view, next view, pending request, plan digest, epoch, origin and measured hold; prepare dual ACK lease before consuming motion once',
        observed='not exercised: GEN8 failed before valid second-view preview or admission'),
]
findings = [
    dict(id='GEN8-REACHABILITY-EVIDENCE-LOSS', status='confirmed_source_and_offline_reproduction', severity='diagnostic_and_evidence_semantics',
        problem='MoveIt tuple error code is discarded; TIMED_OUT(-6), PLANNING_FAILED(-1), and NO_IK_SOLUTION(-31) become the same OBSERVATION_POSE_PLAN_FAILED string, then MOVEIT_UNREACHABLE in the bool/string strict adapter.',
        consequence='All checked timeout rows can be aggregated as strictly unreachable if the finite candidate list is exhausted; GEN8 overall correctly remained incomplete at 4/106 and never admitted view 2.',
        reproduction='test_timeout_evidence_loss.py: 3 original planner+remote adapter cases, 1 original two-variant selector case; 4 passed reproducing current defect.',
        proposed_scope='Preserve typed algorithm outcome/unknown evidence separately from service availability/timeouts. Do not simply map to MOVEIT_TIMEOUT, which currently disables remaining tilt starts and changes scheduling.',
        production_fix_in_this_delivery=False),
    dict(id='GEN8-GENERATOR-GATE-CENTRE-MISMATCH', status='confirmed_by_parallel_numeric_review_pending_candidate_independent_review', severity='candidate_generation',
        problem='Generator derives minimal tilt from retained gap evidence but placement uses current centre; original gate evaluates the actual ray from retained gap centre. About 2.8 mm centre displacement makes nominal minimal angles miss the unchanged 3 mm gain gate.',
        consequence='Both approximately 25.36 degree groups (112 low-angle endpoints) rejected; surviving 106 candidates are all 45 degrees.',
        proposed_scope='Generate additional distance-specific minimal angle using actual current placement and retained measurement geometry, then run unchanged original gain/endpoint/strict/path gates. Preserve old candidates and all budgets.',
        owner='/root/compute_guard_review'),
    dict(id='GEN8-INTEGRATION-COVERAGE-GAP', status='confirmed_test_scope_gap', severity='validation_scope',
        problem='Existing coverage tests establish breadth, ordering and controlled strict successes; they do not establish real-model reachable low-angle proposals from this current-centre/retained-centre mismatch or end-to-end second-view admission.',
        required='Frozen actual GEN8 geometry through generator/order/original endpoint checks, actual URDF FK/IK existence diagnostics, then controlled strict-path success/failure to original admission and dual-ACK/consume-once checks. Keep real motion acceptance separate.')
]
matrix = [
    dict(case='GEN6 startup', evidence='sealed acquired source and mask hashes; actual subprocess READY/EOF/one-release tests', positive='import before select, one committed selection invokes original runner', negative='late original acquisition still rejected; newer tracked frame cannot substitute'),
    dict(case='GEN7 yield', evidence='sealed margin + collision prefix', positive='early local reject does not consume completed-family cap; third candidate supplies second distinct complete family', negative='duplicate family, absent actual grasp collision receipt, ROS/monotonic expiry, safe incumbent precedence, fallback single use'),
    dict(case='GEN8 low-angle generation', evidence='exact req25 retained gaps/current centre/distance lattice and model hash', positive='new proposals clear unchanged gain at actual camera position for near/nominal/far/current distances', negative='multi-gap, translated centre, near/too-far, 0/45 boundary, no finite solution, invalid input; old candidate transforms retained'),
    dict(case='GEN8 bounded strict search', evidence='four recorded ~0.83 s plan failures and 106 original candidates', positive='real source guards and qualified incumbent allow existing 8 s comparison; per-distance coverage survives wrappers', negative='start budget 3 s/6 starts, source reserve and stale ticket stop work; 4/106 remains incomplete not all unreachable'),
    dict(case='historical GEN9 silhouette', evidence='src/alicia_grasp_modes/tests/fixtures/gen9_silhouette_coverage.json, distinct historical experiment', positive='all original candidate transforms retained and existing coverage improvements retained', negative='47 failed 20 ms IK hints remain unknown; no new current-session GEN9 claim'),
    dict(case='supplement preview to admission', evidence='production gateway/task/measurement tests with sealed-scope identifiers', positive='same session and view 2 proof -> non-motion admission -> dual executing ACK -> exact lease consumed once -> 3 matching new frames', negative='changed selection/epoch/plan/source, stale digest, duplicate callback, second consumption, missing ACK, ROS or monotonic equality at cutoff, manual mode or insufficient frame-completion proof'),
]
report = dict(schema=1, kind='independent_offline_whole_chain_review', production_modified=False,
    real_ros_service_calls=0, motion_commands_sent=0, temperature_queried=False,
    hardware_success_claimed=False, review_complete=True,
    candidate_patch_review_pending=True, record=str(R), inputs=[evidence(p) for p in inputs],
    source_sha256={p: sha(W/p) for p in source_paths},
    source_scope='analysis-time worktree snapshots, not deployment attestation',
    budget_and_authority_chain=budget, task_timeline=task_rows, findings=findings,
    unified_validation_matrix=matrix,
    defect_reproduction=dict(test=evidence(W/'.runtime/gen8_end_to_end_review_20261012/test_timeout_evidence_loss.py'),
        tests=4, passed=4, seconds=.92, tool_output_chunk='c9016a',
        meaning='passes prove existing negative-evidence information loss; they do not certify a fix',
        first_harness_run='failed due to guessed fixture coordinates and fixture mode label; harness assertions corrected before successful repeat; no production code changed'),
    constraints=['Do not extend 30/90/600 s or strict 3 s/6-start budgets.',
        'Do not delete collision/path samples or relax original gain, projection, source, epoch or admission gates.',
        'Pose IK existence is not collision-free path evidence or physical-grasp success.',
        'No real second-view admission or grasp success was observed in GEN8.'])
OUT.mkdir(exist_ok=True)
(OUT/'end_to_end_review.json').write_text(json.dumps(report, ensure_ascii=False, indent=2)+'\n')
lines = [
    '# GEN8 整链独立离线审查', '',
    'GEN8 已通过启动、第一观察站测量和近场让出；失败发生在第二观察站规划，尚未进入第二视角准入或执行。启动→首站→近场→yield→补视规划的证据必须与尚未实测的 admission 分开。', '',
    '| 阶段 | 原期限 / 边界 | 本轮证据 |', '|---|---|---|',
    '| 启动 | 原采集源 0.8 秒；预热只 import，commit 后一次运行 | GEN6 的 0.89658 秒过期已在 GEN8 启动避免 |',
    '| 外层会话 | ROS 600 秒 + gateway monotonic；最多 2 个视角 | 首站活动会话建立；未授权超过 2 站 |',
    '| 首站 | 双 ACK、同一执行 lease、3 帧新测量 | 已完成；源 stamp 在 JSON |',
    '| 近场 | 原 90 秒 phase | 本轮于原期限内让出 |',
    '| yield | min(30 秒，phase 留 2 秒)；ROS 与 monotonic | 11.517 秒取得两完整 family + 一个实际 grasp collision receipt；未覆盖 GEN7 early-reject 分支 |',
    '| 补视搜索 | FK 2 秒、hint 3 秒、strict tilt 3 秒/6 启动；合格 incumbent 后才有 8 秒比较 | 4/106，耗时 3.313293 秒，其余 102 未检查 |',
    '| admission | 原源、frame、phase、session/monotonic 边界；exact proof + dual ACK + consume once | 无有效第二 preview，未触发 |', '',
    '确认问题：最小倾角生成和实际 gain 验收使用的中心不同，约 2.8 mm 偏差使较小倾角组全部被原 3 mm 门拒绝。并行实现只应补充按实际中心和距离求得的候选，再走原门；不得以延预算、放宽门或删采样解决。独立候选审查与组合测试待固定版本后补充。', '',
    '次要确认问题：MoveIt TIMED_OUT 等 error_code 在 planner→bool/string service→remote 中丢失，均变成 MOVEIT_UNREACHABLE。已用原 planner、adapter 和 selector 无 ROS 复现 4 项。GEN8 整体仍正确报搜索不完整，没有越权动作。不能直接改为现有 MOVEIT_TIMEOUT，因为该代码还会禁用后续 tilt 调度；本次仅记录诊断缺陷。', '',
    '统一验收需把封口 GEN6/7/8 与历史 GEN9 fixture 连起来：实际几何生成/原门、保持旧候选、near/far 和多个 gap、严格预算/有效 incumbent、source/ticket/epoch 失效、补视 proof 到 admission/dual ACK/lease 一次消费。当前已有大量分层测试不能替代这条联合验证；真实 URDF 的 IK 有解也不能替代碰撞路径或实物抓取成功。', '',
    '所有检查离线；未调用真实 ROS 服务、未控制机械臂、未查询温度、未修改生产代码。完整证据路径、SHA256、两类时钟以及矩阵见 end_to_end_review.json。',
]
(OUT/'end_to_end_review.md').write_text('\n'.join(lines)+'\n')
print(json.dumps({name:sha(OUT/name) for name in ('end_to_end_review.json','end_to_end_review.md')}))
