# 2026-10-23 首帧登记前的近场处理提示分类

当前状态：已复现、修复并加载；188 项定向检查、41 个相关文件的 1,118 项回归全部通过，r6 已实际经过等待并完成近场候选评估；完整补充视角抓取尚未成功。

## 发生条件

记录 `grasp_records/20261023T123955.691118Z_0e0904a3b1cd4ec69c64b5c7ce4f5d62` 的补充观测主运动、观测站验收和三帧测量资格均通过。进入接触规划后，有五个连续 `tracked` 来源：`1792759263469938516`、`1792759263870786905`、`1792759264270423412`、`1792759264672803401`、`1792759265004147291`。

远端在 `1792759265492500543` 被录到一条无权限 Preview：`valid=false`、`candidate_source=near_field_pending`、无 plan_id/target，诊断为 `TARGET_PROCESSING_PENDING: current geometry expired; identity only`，源时间 `1792759265475934743`。

旧任务端只有在 `_station_task_record` 已存在时才识别此提示；本地首帧登记尚未完成时，提示进入原接触方案阶段检查，触发 `NEAR_FIELD_PLAN_PHASE_INVALID` 并立即结束。任务失败源时间 `1792759265532953023`，producer 的首条丢失观察时间 `1792759265562286376`，晚约 29 ms。不能把停止后的 `station_frame_completion_qualification_failed` 当成最先的任务失败，也不能仅凭 producer 的五份状态断言 task 的全部登记条件已通过。

## 修复

`StationComputeWaitTaskMixin._copy_near_field_preview_candidate` 用既有 `_station_task_receiving()` 限定作用范围，在首个本地登记前也识别原有的 invalid/PENDING 提示。它只返回原有的非终止等待码，既不创建记录、恢复几何或授权运动，也不改变原任务/阶段期限。登记完成后，晚到提示同样不能把有效记录重新置为 pending。

已经退休的站点仍优先返回 TARGET_LOST；错误来源、错误诊断、valid=true、已解除接收状态的消息不进入这一分支。完整登记、来源绑定和执行检查保持。

## 验证

新测试覆盖 object/mask/status 的六种次序，以及提示先到、重复提示、登记后晚到提示、站点退休和错误类型。旧代码六个正例均以原阶段错误拒绝，五个反例通过。初次测试采集遗漏导入 `configured` fixture，11 项 setup error 原回执保留；补齐测试依赖后复现生产拒绝，再应用生产修改。最终定向 188/188 通过，8.764 秒，无外部访问。

证据在当日 `arrival_margin_repair_r1/initial_pending_handoff_r1/`（前像、补丁、精确消息顺序），以及相邻 `initial_pending_before_r1/`、`initial_pending_before_r2/`、`initial_pending_focused_r1/`、`initial_pending_full_r1/`。完整目录前缀见补充视角搜索记录。

扩大回归两进程耗时 73.044 秒，0 跳过、无遗漏或重复、无外部设备/网络访问；源码前后 SHA256 一致。不是全仓回归。

加载仅替换空闲任务节点，PID 7921 → 132942；驱动、上位机、网关、相机及两个计算节点保持原实例。原 task 未配置 respawn，首次准备因此停止；随后替换在旧 task 退出后误等其已消失的状态话题中断，恢复脚本又在新节点完整注册 reset 服务之前完成了过早的图检查。两次中断回执原样保留，新 task 已完成原 reset 服务确认、完整静止/手动状态检查和绑定远端健康核验，最终回执为 `initial_pending_handoff_r1/online_reload_final/result.json`。整个加载过程没有运动命令。

实机 r6：`grasp_records/20261023T125757.519152Z_2e8b01f5ecf34212b1f217ef5e5fc795`，generation 16。观测主运动 29.863 秒，status 3 / error_code 0，到位 12.077 mm / 2.160°，原观测站检查通过。任务完成近场候选评估后以 `NEAR_FIELD_SURFACE_VIEW_REQUIRED` 结束，未再因首帧登记前提示出现阶段错误。32 个桌面候选与 2 个模型候选被扫掠检查拒绝，另 6 个双侧证据不足、4 个阶段配置不可用。无闭爪，manual=true、自有回执及最终静止检查通过。初始规划 20.807 秒，活动任务 47.338 秒；原失败结果保留。
