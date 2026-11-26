"""Seal actual portable findings and the completed native order component."""
from datetime import datetime, timezone
import json
from pathlib import Path
import sys

W = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(W))
from simulation_validation.evidence import reference, checked_path, write_new
from simulation_validation.isolation import _storage

C = Path('/home/zhuyupei/ssd_data/实验记录/Robot-Controller/maintenance/simulation_supplement_completion_20261109T041430Z')
D = W/'.runtime/simulation_resume_r1017/staging_resume_r1578'
O = C/'production_transfer_status_r1610'
P = C/'checkpoint_r1611'
component = C/'prepare_order_component_r1608/results.json'
assert reference(component)['sha256'] == '1597dbf0b9fb6ac2e3eda5e5d4e19e92f5aeb8f16515129b374fa3c3a77247e8'
result = json.loads(component.read_bytes())
assert result['all_passed'] and result['collected'] == result['executed'] == 16
assert not result['source_changed'] and result['staging_and_generated_sources_unchanged']
assert not any(result[k] for k in ('failures', 'errors', 'skipped', 'physical_steps',
    'hardware_connected', 'candidate_repair_applied', 'hardware_failure_reproduced'))
assert len(result['native_and_cases']['positives']) == 3
assert len(result['native_and_cases']['negative_codes']) == 13
for name in ('native_build', 'case_receipts'):
    checked_path(result['native_and_cases'][name])
old = json.loads((C/'checkpoint_r1606/PROGRESS.json').read_bytes())
assert old['full_task_result_pending'] is False and old['user_paused'] is False
control = json.loads((C/'checkpoint/PAUSED.json').read_bytes())
assert control['user_paused'] is False
evidence_index = D/'production_transfer_status/REFS.json'
assert reference(evidence_index)['sha256'] == 'd2c426956b538899c426e39ea1e691b1035d2eaf1298baeda0c081b1e1b32737'
evidence = json.loads(evidence_index.read_bytes())
for value in (evidence['mapped_contact']['production_original'],
              evidence['rgb_valid_none']['production_original'],
              evidence['mapped_contact']['patch'], evidence['rgb_valid_none']['patch'],
              evidence['review']):
    checked_path(value)
source = checked_path(old['source_manifest'])
storage, binding = _storage(O, 'ssd')
assert binding['filesystem_uuid'] == '32eb02e3-31f1-42c4-9b1a-6af81f5751e3'
O.mkdir()
status = O/'STATUS.md'
status.write_text('''# 仿真已给真机业务源码带来的成果

已有两项可审阅的业务修复补丁，均在补视、再感知、重规划、接近至双侧受力闭合的真实 MuJoCo 任务中实际调用。生产源码尚未同步，真机效果尚未验收。

| 业务问题 | 修复内容 | 实际证据与范围 |
|---|---|---|
| 预抓取几何验证用错静止参考 | 重定时轨迹首点允许非零加速度；它不能充当已完成静止控制参考。补丁改用现有 provider 的真实已完成静止参考，保留轨迹与原几何检查。 | 441项定向检查通过；完整物理任务中 physical/wire 两域实际调用并通过。仅覆盖 mapped 分支。 |
| 感知有效像素掩码的 None 交接错误 | 无额外整流无效区时返回 None，下游要求布尔图。补丁在调用处构造同尺寸有效布尔图，显式无效像素仍保留。 | 118项 caller 及相关检查通过；完整物理任务保存的两对实测面冻结输入/返回通过。共同面身份回退尚未验证。 |

两项补丁共修改两个业务文件、新增一个 helper。相关来源、补丁与实际调用记录由相邻 REFS.json 引用。

完整物理任务1583及审核1589通过补视至双侧受力闭合的独立阶段与原30项物理检查；到位录制仍丢弃30条，不能称全部32项取证通过。未测试抬升，未证明真机抓取成功。

## 新确认的交接机制，修复尚未完成

新任务1599的前三段动作成功，但在第4段预抓取提交前被 REFERENCE_PREPARE_NOT_STATIONARY 拒绝：相同静止命令的新写入身份已经更新，原 SDK 订阅缓存尚未看到新消息，pending_complete=false。该次未下降或闭合，计算、执行和存储预算均未耗尽。

本轮1608直接编译未改字节的原 C++ 服务和事务内核，用明确标注的构造组件输入固定交付顺序。16项全部执行通过，无失败、错误或跳过：SDK交付前，同一原请求被拒；交付后，同一原请求通过driver/hardware准备，字节与绝对截止时间不变；13项负控继续得到原拒绝码。全程0次物理步进。

原服务会查询保留的历史SDK/encoder样本，因此不能只看底层精确时间戳检查，就断言旧请求交付后必然需要重新生成。本轮实测已确认完整服务的这一行为，并修正此前1607报告的相关推断。该组件验证了交接机理，不是1599原始请求的逐字节回放，也没有复现某次历史真机失败；尚未应用新的等待/调度修复，不能列为第三项已解决补丁。

## 当前可迁移程度

现阶段可迁移成果主要是修复错误拒绝与数据语义交接，抓取策略或整机成功率的提升还不能量化。仿真时钟、虚拟反馈、Windows渲染、诊断压缩、加速限值及模型求解参数用于独立仿真，不应整体带入真机执行入口。业务补丁回迁后，仍需用真实相机、控制参考、反馈、回执及实际时效做验证。

下一步是围绕已复现的交付窗口冻结一项有限修复，保留原静止、来源、所有权和截止检查，再做完整物理任务对照。本报告未部署生产代码、未连接硬件或启动新物理任务。
''', encoding='utf-8')
write_new(O/'REFS.json', dict(schema=1, at_utc=datetime.now(timezone.utc).isoformat(),
    status=reference(status), original_portable_evidence_index=reference(evidence_index),
    prior_status=reference(C/'production_transfer_status_r1607/STATUS.md'),
    prior_status_correction=reference(C/'production_transfer_status_r1607/CORRECTION_SERVICE_HISTORY.json'),
    current_simulation_source=reference(source), last_successful_phase_review=evidence['review'],
    current_full_trial_failure_review=old['trial_review'], component_result=reference(component),
    component_native_and_cases=result['native_and_cases'],
    component_independent_review=reference(D/'prepare_stationary_independent_review/FINAL_REVIEW.json'),
    physical_phase_source=evidence['physical_execution_source'],
    mapped_patch=evidence['mapped_contact']['patch'], rgb_patch=evidence['rgb_valid_none']['patch'],
    read_only_timing_comparison=reference(C/'performance_comparison_r1605/results.json'),
    production_edit_applied=False, hardware_tested=False, lift_tested=False,
    source_modified=False, helper=reference(__file__), storage_binding=binding))
storage.validate(O, expected=binding)
checkpoint_storage, checkpoint_binding = _storage(P, 'ssd')
assert checkpoint_binding == binding
P.mkdir()
progress = dict(old)
progress.update(at_utc=datetime.now(timezone.utc).isoformat(),
    previous=reference(C/'checkpoint_r1606/PROGRESS.json'), storage_binding=checkpoint_binding,
    deterministic_reproduction_executed=True,
    deterministic_reproduction_scope='constructed order component over actual unchanged endpoint; not historical raw wire or hardware replay',
    prepare_order_component=reference(component), production_transfer_status=reference(status),
    service_history_correction=reference(C/'production_transfer_status_r1607/CORRECTION_SERVICE_HISTORY.json'),
    measured_comparison=reference(C/'performance_comparison_r1605/results.json'),
    next_work='Finite isolated driver-PREPARE delivery-wait/scheduling correction with unchanged request deadlines and original predicates, then affected regression and a separately frozen physical comparison.',
    new_prepare_repair_applied=False, new_physical_task_started=False,
    source_modified_by_checkpoint=False, helper=reference(__file__))
write_new(P/'PROGRESS.json', progress)
(P/'PROGRESS.md').write_text(
    '1608原C++完整服务交付顺序组件16/16通过，12.040秒host总耗时（包括收集、执行和审计），0物理步。'
    '同请求字节/绝对截止不变，SDK交付前拒绝、真实callback交付后准备通过；13负控保持原拒绝。'
    '仅构造组件输入，不是1599原始wire或历史真机回放；新PREPARE修复尚未应用。\n\n'
    '已保存两项可迁移业务修复与当前限制，见production_transfer_status_r1610。此前1607服务历史段的推断由更正与本轮实测说明覆盖，历史文件保留。'
    '1605计时比较已完成，只作描述，1599短失败时长不算完整任务提速。\n\n'
    '1599/1600失败及所属服务清理结论不变；最近闭合通过仍是1583/1589来源1562，当前1592并未完整闭合通过。'
    '当前继续工作、未暂停、无新截止，生产源码未改，未连接硬件、未测试抬升。\n', encoding='utf-8')
checkpoint_storage.validate(P, expected=checkpoint_binding)
Path('/tmp/simulation_current_checkpoint_path').write_text(str(P)+'\n')
print(json.dumps(dict(status=reference(status), checkpoint=str(P), component_passed=True,
    new_prepare_repair_applied=False), ensure_ascii=False))
