"""Save a verified, read-only answer about portable simulation findings."""
from datetime import datetime, timezone
import hashlib
import json
from pathlib import Path
import sys

W = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(W))
from simulation_validation.evidence import reference, write_new
from simulation_validation.isolation import _storage

C = Path('/home/zhuyupei/ssd_data/实验记录/Robot-Controller/maintenance/simulation_supplement_completion_20261109T041430Z')
D = W/'.runtime/simulation_resume_r1017/staging_resume_r1578'
O = C/'production_transfer_status_r1607'
base = D/'production_transfer_status/REFS.json'
assert reference(base)['sha256'] == 'd2c426956b538899c426e39ea1e691b1035d2eaf1298baeda0c081b1e1b32737'
refs = json.loads(base.read_bytes())
verified = {}
def verify_all(value):
    if isinstance(value, dict):
        if set(('path', 'sha256')).issubset(value):
            path = Path(value['path'])
            digest = hashlib.sha256(path.read_bytes()).hexdigest()
            assert digest == value['sha256'], (str(path), digest, value['sha256'])
            verified[str(path)] = digest
        for child in value.values():
            verify_all(child)
    elif isinstance(value, list):
        for child in value:
            verify_all(child)
verify_all(refs)
checkpoint = C/'checkpoint_r1606/PROGRESS.json'
latest = json.loads(checkpoint.read_bytes())
assert latest['full_task_result_pending'] is False and latest['user_paused'] is False
assert latest['first_stopping_reason'].endswith('REFERENCE_PREPARE_NOT_STATIONARY')
for key in ('trial_review', 'first_failure_analysis', 'independent_timing_analysis'):
    verify_all(latest[key])
storage, binding = _storage(O, 'ssd')
assert binding['filesystem_uuid'] == '32eb02e3-31f1-42c4-9b1a-6af81f5751e3'
O.mkdir()
status = O/'STATUS.md'
status.write_text('''# 仿真对真机源码的实际产出

目前有两项可审阅的业务源码修复候选，已经在真实 MuJoCo 补视至双侧受力闭合任务中实际调用。生产源码尚未修改，也未做真机验收。

| 问题 | 原行为及修改 | 已有验证与范围 |
|---|---|---|
| 预抓取几何验证用错参考 | 原调用把重定时轨迹首点当作静止控制参考，合法非零加速度也会被拒绝；候选改用现有 provider 提供的实时已完成静止参考。 | 441项定向检查通过，完整物理任务中 physical/wire 两域实际调用并通过。仅覆盖 mapped 分支，原轨迹和几何检查保留。 |
| 感知有效像素掩码的 None 语义丢失 | 未设置额外整流无效区时返回 None，下游却要求布尔图；候选在调用处构造同尺寸有效布尔图。 | 118项 caller 及相关检查通过；完整物理任务中保留的两次实测面冻结输入/返回通过。显式无效掩码仍保留，共同面身份回退尚未验证。 |

上述任务1583及审核1589已完成补视、再感知、重规划、接近和双侧受力闭合，原30项物理检查通过；到位记录仍有30条丢弃，因此不能称全部32项取证检查通过。未测试抬升。

新发现但尚未修复的是预抓取准备前的消息交接窗口：同一静止保活命令已成功写出，订阅端还只有上一条消息时，pending_complete=false，原 PREPARE 拒绝。真机驱动也有相同的精确时间戳检查；还缺固定交付顺序复现，不能直接宣布历史真机失败的根因已证。

新消息到达后，原准备请求仍绑定旧 SDK 时间戳，直接重试也会受到原 binding 检查。因此修复应研究消息交接与来源快照/请求构造的先后关系，不能靠放宽静止检查或不断续期。当前1599对此留下了新的失败反例，前三段动作成功，但未提交预抓取、未下降或闭合；并非计算、执行或存储预算耗尽。

时钟替换、虚拟反馈、Windows渲染、诊断记录压缩、仿真速度与模型求解对照用于仿真本身，不应整体覆盖真机执行入口。它们不能证明真机性能提升。现有两项补丁共修改两个业务文件、新增一个 helper，回迁时仍需绑定实际生产版本，并用真实相机、反馈和执行回执验证。

精确补丁、来源和实际调用记录见本目录 REFS.json。当前工作未暂停；本文件仅保存状态，不部署、不连接硬件或启动物理任务。
''', encoding='utf-8')
write_new(O/'REFS.json', dict(schema=1, at_utc=datetime.now(timezone.utc).isoformat(),
    status=reference(status), verified_original_evidence_index=reference(base),
    verified_artifact_count=len(verified), verified_artifact_sha256=verified,
    latest_checkpoint=reference(checkpoint), last_successful_review=refs['review'],
    pending_failure_review=latest['trial_review'],
    mapped_patch=refs['mapped_contact']['patch'], rgb_patch=refs['rgb_valid_none']['patch'],
    production_edit_applied=False, hardware_tested=False, lift_tested=False,
    source_modified=False, helper=reference(__file__), storage_binding=binding))
storage.validate(O, expected=binding)
print(json.dumps(dict(output=str(O), verified_artifacts=len(verified), status=reference(status)), ensure_ascii=False))
