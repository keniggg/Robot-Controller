两行 `rgb_valid is None` 修复的候选已在 1510 完整任务中走完补充视角、再感知、重规划、预抓取、接近下降和双侧受力闭合。经独立只读补证，1518 的原 30 项物理链路检查及候选完整阶段验收通过。生产文件仍为 6f31 基准，候选 e24 未部署真机。此附件补充 [原回迁准备说明](/home/zhuyupei/alicia_wa_full/.worktrees/protocol-v3-upgrade/.runtime/simulation_resume_r1017/staging_resume_r1499/production_patch_readiness/README.md) 的“完整任务待结果”状态，原材料与历史结果均保留。

实际运动为 100,224 次 `mj_step`，推进 200.448 秒仿真时间，物理 worker 用时约 645.136 秒真实时间。闭合终点左右接触法向力分别约 0.217337 N、0.226964 N，实测内间隙约 26.116 mm。这里通过的是已限定的独立 MuJoCo 补视至受力闭合阶段；没有抬升或真实触觉结果，也没有实时性能或真机验收结论。结果见 [1518 独立复核](/home/zhuyupei/ssd_data/实验记录/Robot-Controller/maintenance/simulation_supplement_completion_20261109T041430Z/runtime_review_r1518/results.json)。

证据分层如下：

| 证据 | 实际结果 | 能支持的结论 |
|---|---|---|
| 1497 调用边界检查 | 118 项通过，无失败/跳过 | None 规范化及原输入约束的有限验证 |
| 1503 候选接线检查 | 61 项通过，无失败/跳过 | 实际候选模块、回调、时钟与观察器来源接线 |
| 1510 完整任务、1518 复核 | 原 30 项物理检查通过，候选阶段通过 | 本场景真实物理补视至双侧受力闭合链路 |
| 1516 ARM 审核修正检查 | 25 项隔离检查通过，无跳过 | 严格区分组件遥测不适用和实际 graph 命令证据 |
| 全部 32 项证据检查 | **未全部通过** | 到达阶段诊断捕获仍不完整 |

[1511 原失败](/home/zhuyupei/ssd_data/实验记录/Robot-Controller/maintenance/simulation_supplement_completion_20261109T041430Z/runtime_review_r1511/results.json) 未改写：它在审核 ARM 同词保持时对组件专用字段调用 `any(None)` 报错。1517 固定了有限补证计划，1516 的 25 项检查在内核隔离下实际通过，1518 以原 ARM 的零命令检查、实际 SDK 提交和连续物理 ctrl 相同等证据完成补证。`None` 没有被改写成零；没有重跑物理任务，原其余 31 个 check 及无关字段逐字段保留。

两次实际冻结输入/返回分别为 0002→0003、0047→0048：原冻结函数都被真实调用一次，无异常，均返回绑定原输入的 `FrozenMeasuredFace`；检查回调来源均精确绑定候选 SHA `e24ce1cf27fbcdfeda17131f7ec804007368c91321e67d7be4b08cb089a5c858`，冻结函数来源为原 d92f 模块。六条已保留外观返回均为 `ORIGINAL_HISTOGRAM_PASS`、`fallback_attempted=false`、`measured_face_present=true`。**因此这次确认了真实调用和参考冻结，没有验证共同面身份回退成功。** 两份冻结审计仍显示固定训练样本未准备成功，具体限制与下一有限验证建议见 [FALLBACK_SCOPE.md](/home/zhuyupei/alicia_wa_full/.worktrees/protocol-v3-upgrade/.runtime/simulation_resume_r1017/staging_resume_r1499/production_patch_readiness/FALLBACK_SCOPE.md)。

到达阶段诊断保存 90 条记录、丢弃 20 条，`complete=false`，所以 `diagnostic_dataset_accepted=false`、`all32_evidence_checks_passed=false` 保持不变。两次冻结的输入/返回配对完整，只能支持这两次调用的行为结论；不能把它扩成整个诊断数据集完整，也不补造丢弃记录。

这份成果支持继续把这个明确的调用边界修复作为可审阅回迁候选。物理源时钟、虚拟反馈/执行、仿真速度和模型参数、独立闭合终点等仿真适配仍不能整体搬到真机。此次没有证明所有源码问题已解决，没有把以前真机失败重新分类为成功，也没有把以前失败统一归因于 None。

[完整 SHA256 与证据索引](/home/zhuyupei/alicia_wa_full/.worktrees/protocol-v3-upgrade/.runtime/simulation_resume_r1017/staging_resume_r1499/production_patch_readiness/FULL_TASK_VALIDATION.json) 绑定 1511、1516、1517、1518、1497、1503、两次冻结记录、六次外观返回、原回调来源和候选补丁。当前新增的仅是这份说明及 JSON 附件。
