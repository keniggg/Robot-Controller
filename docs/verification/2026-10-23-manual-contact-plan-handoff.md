# 2026-10-23 PDT：手动切自动的方案交接修复与到位补偿问题

本轮已修复并在线验证 `CONTACT_PREGRASP_PUBLISHED_PLAN_REQUIRED`。`high_accuracy` 保持启用，`saved_baseline` 保留但未使用。新尝试真正执行了预抓取轨迹，随后因实测到位误差和局部补偿预测不合格结束；未执行补偿轨迹、接近或闭爪，不能记作抓取成功。结束时 GUI 自身回执确认手动，任务与控制器空闲，20 个 SDK 样本稳定。

## 已解决：手动接管错误清除了空闲事实

旧流程先观测到任务 inactive；进入手动时，`DirectContactTaskAuthority.revoke()` 连同动作租约一起清除了 inactive 源戳，并设置 active 已见。切回自动后没有新的 inactive 消息，后续真实 active 不能创建原任务预算。提前发布的方案仍在缓存，但缺少相应任务绑定，不能转换成预抓取回执。延长等待或重复发布不能修正这一状态。

修复只在手动接管且任务确实仍空闲、没有租约/已消费预算时保留原 inactive 事实。已有任务权限、轨迹资格和发布缓存仍撤销；执行中接管、断连、SDK epoch 变化、时钟回退及过期仍要求新的真实生命周期。未增加消息、回执、期限或几何放行条件。方案摘要、源时间、模式/代次、当前任务及完整路径检查保留。

同时修正该服务在上下文尚未建立就拒绝时的清理异常：`context=None` 不再触发对不存在 `_compensation_visual_context` 的访问，原拒绝原因能够正常返回。涉及生产代码仅三个文件：`direct_contact_authority.py`、`contact_pregrasp_gateway.py`、`motion_gateway_node.py`。本次精确增量在证据目录 `repair.patch`，之前已有工作未回滚。

## 软件和部署证据

- 原代码在 direct/observe_return 两种策略均复现原报错；修复后原消息重放立即完成交接，原方案 ID 与摘要不变。录包接收顺序不冒充原网关的私有回调时序，软件重放的初始状态假设保留在原报告。
- 最终 33 个完整相关测试文件、1,090 个不同用例通过，收集/执行清单完全一致，无重复、遗漏或外部网络/设备访问。两进程实测 51.425 秒；这是相关回归，不称为全仓完整回归。覆盖旧方案、无发布、无效/过期、身份/配置变化、手动接管、任务期限、连续路径和碰撞拒绝。
- 初次定向测试暴露早期拒绝的清理异常，先前诊断日志保留；最终生产修复及测试不靠补造该字段通过。
- 只由原 roslaunch 父进程重载 gateway：PID 7895 → 86366；其他 16 个节点原实例保持。重载前后真实关节位置、控制 epoch 和配置一致，保持手动。远端健康核验绑定当次 remote PID 62357、启动证据、协议版本 3 与候选字段，未用旧健康结果替代。
- 没有查询温度、失能关节、修改相机方案或放宽运动检查。

## 本次实机结果

封口记录：`grasp_records/20261023T071638.014678Z_91093379d8ba4cd0826781e062d4a0ea`。原始分类 `failure`。

| 环节 | 本轮证据 |
| --- | --- |
| 新选择与方案 | generation 9；plan `8278e97b683b2aab694723a9`；选择完成至接收初始已发布方案约 16.442 秒 |
| 方案交接 | 通过既有方案、审计和网关执行入口，实际提交一个 arm goal |
| 主运动 | goal `/motion_gateway-1-1792739831.652`，轨迹 97.298 秒，结果 status 3 / error_code 0 |
| 物理到位 | 编码器 FK 位置误差 15.329 mm、姿态误差 1.219°；位置超过原 10 mm 验收限 |
| 补偿 | 原有限引导预测 13.625 mm，`PREGRASP_HELD_AXES_GUIDE_DOES_NOT_REACH_FIXED_GOAL`；在发送前拒绝，实际没有补偿 goal |
| 闭爪 | 0 个 hand goal；无实物夹持成功 |
| 收尾 | GUI manual=true，任务 inactive，arm 为已完成，hand 无活动目标，SDK 稳定，录制与资源采样进程结束 |

资源采样覆盖本轮实际任务，和空闲验证分开。任务启动到 arm goal 的准备墙钟约 13.485 秒，包含计算与等待；控制器运动约 97.305 秒，结果后约 1.213 秒结束到位检查。准备阶段 gateway 平均约 0.671 个 CPU 核、峰值 RSS 298.56 MiB；相机约 0.472 核，GUI 约 0.478 核。相机、感知、预测客户端、控制、GUI 与录制/runner 的分进程数据见 `actual_validation/task_resources_and_result.json`，不把控制器运动等待称为计算耗时，也不推断未采样远端服务器 CPU。

## 未解决：主运动后的跟随偏差超出原局部补偿能力

32 count（每轴约 2.8125°）和保持 Joint2/Joint5 是既有局部补偿约束，本轮源码/参数未缩小。历史上 Joint5 补偿曾产生实测摆动，随后采用保持弱响应轴；同样预算也确有 7 步补偿从 17.874 → 5.903 mm 的实机记录，见[历史预算引导验证](2026-09-20-pregrasp-budget-guide.md)和[腕部振荡来源](2026-09-20-wrist-oscillation.md)。这些历史成功到位不能推成所有姿态可补偿，也不能改写为整轮抓取成功。

本轮 exact executed endpoint 为 SDK counts `[827,1593,2916,2008,1280,2189]`。发送前录到的 SDK−实测偏差为 `[-3,4,15,0,0,-2]` count，到达时变为 `[1,17,15,0,-1,6]`；Joint2 增加 13 count，Joint6 增加 8 count。以发送前录到的偏差保持不变重算，端点误差为 9.001 mm；真实到位为 15.329 mm。这是冻结反馈的反事实对照，发送前样本不冒充规划器私有快照；证据支持跟随偏差变化侵蚀到位余量，尚不能断定固件/负载变化的唯一原因。

为核查是否仅是原搜索漏解，额外在同一 32-count 范围、原固定两轴与 5°姿态门内做 18 个起点的独立数值搜索：两进程 0.392 秒，最好量化候选为 13.435 mm，仍未达到 10 mm。这不是全局不可达证明，也没有进行新路径授权或硬件命令。首次诊断只有 JSON 序列化失败，无保存结果；可复现修正版脚本为 `.runtime/diagnose_contact_arrival_bounds.py`。

下一问题应围绕主运动对后续跟随偏差的预测，以及实测到达后与完整重规划/局部补偿之间的衔接。当前未修改补偿预算、固定轴策略、验收限或执行次数，未对该问题宣称修复。

## 回溯入口

所有新日志与证据直接写 SanStand，没有上传或清理。相对实验根目录的证据位置：

`ros_log/full_latest_gen41_restart_20261018T011222Z/gen58_resume_r1/observation_pose_fix/held_lattice_fix_r1/seed_wait_fix_r1/contact_feedback_fix_r1/actual_gen63_baseline_validation_20261023T041149Z/high_accuracy_grasp_r1/handoff_repair_r2/`

入口 `summary.json` 保存本次生产增量前后 SHA256、测试/重放/部署依据与当前状态；`actual_validation/endpoint_analysis.json` 保存精确端点、反馈源戳和失败报告；`bounded_search.json` 保存范围内搜索及其限制。完整录制、原授权、原结果与回执仍在上述 grasp_records 目录。源码版本为 GEN63 当时工作树加本次有界交接增量，尚未提交或上传。
