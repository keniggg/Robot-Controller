# 2026-10-23 空闲期间 SDK epoch 更新后的接触方案交接

当前状态：已复现、修复并加载；定向 130 项、扩大相关回归 1,633 项均通过。后续 r5–r11 已结束，观测任务能够启动，但均未完成补充视角实物抓取。修复后相同 epoch 变化条件下的直接接触实机成功仍未单独确认，不能继续写作“验证进行中”或将其他阶段通过当成此项完整验收。最新状态见 [24 小时复盘](2026-10-23-supplemental-grasp-24h-review.md)。

## 原始问题

r4 记录 `grasp_records/20261023T123356.124363Z_494636d882e3458784e9c029229d60d7` 中，直接接触计划 `c04fb324be05b59773145388` 已发布并通过审计。预抓取仍以 `CONTACT_PREGRASP_PUBLISHED_PLAN_REQUIRED` 拒绝，0 个机械臂 goal，无闭爪，已恢复手动。

记录显示上一轮真实 inactive 源时间为 `1792742478450813770`；本轮 SDK epoch 已变成 `1792757948673927919`，晚于该 inactive 事件。网关从上一轮一直运行，epoch 回调会清空直接任务的空闲事实；随后重新收到相同源时间的锁存 inactive 消息会被去重。新任务虽有真实 active 边沿，却无法建立固定任务预算，导致已发布的初始方案不能完成交接。前一次手动切自动修复只保护了手动模式回调，没有覆盖 SDK 参考更新。

真实回调链离线复现旧代码在 direct、observe_return 两种策略均产生同一拒绝；其余 8 个故障注入仍拒绝，原红项回执保留。此次未延长等待、不重发方案、不制造新的空闲事件。

## 修复

`motion_gateway_node.py::_control_reference_epoch_cb` 使用既有 `preserve_inactive=True`：参考更新继续清除发布缓存、回执和已创建的任务权限，但保留确实已观测、尚未消耗的 inactive 事实。新任务必须经过真实 active 边沿，绑定新 epoch、新选择、实际已发布方案和原始固定期限。

已开始、漏接、无效、过期任务均不能借该选项重建预算；活动任务期间 epoch 变化仍立即撤销。未观测 inactive 不能造出任务，旧 epoch 方案不能复用，缺失/撤销/过期/改配置/改目标的方案继续拒绝。运动几何、完整路径、实际开口、到位和控制确认检查不变。

## 验证与回溯

新增 `test_contact_epoch_handoff.py` 使用真实回调、任务权限和服务链，几何/控制器沿用明确的测试替身。首轮修复测试的两个断言因 `rospy.Time.from_sec(9.1)` 浮点截断差 1 ns 失败；测试改为整数秒/纳秒构造，不改变生产时间规则。随后定向 130/130 通过，2.754 秒。

扩大回归 48 个相关完整文件、1,633/1,633 通过，0 跳过、无遗漏或重复、无外部设备/网络访问，两进程 76.649 秒。源码前后 SHA256 一致；不是全仓回归。

原 roslaunch 父进程只替换空闲 `/motion_gateway`，PID 94969 → 129913；其他节点原实例、参数、手动状态和关节静止保持。远端仍为已验证的新规划进程 126528，启动绑定和新鲜健康响应通过。重载期间没有机械臂运动命令。

证据位于实验根目录下共同前缀：

`ros_log/full_latest_gen41_restart_20261018T011222Z/gen58_resume_r1/observation_pose_fix/held_lattice_fix_r1/seed_wait_fix_r1/contact_feedback_fix_r1/actual_gen63_baseline_validation_20261023T041149Z/high_accuracy_grasp_r1/arrival_margin_repair_r1/`

- `idle_epoch_handoff_r1/`：原始事件、源码前像、SHA256 和修复补丁。
- `epoch_handoff_before_r1/`：旧代码相同错误复现。
- `epoch_handoff_focused_r1/` 与 `epoch_handoff_focused_r2/`：测试时间构造修正前后记录。
- `epoch_handoff_full_r1/`：扩大回归。
- `epoch_gateway_reload_r1/`：空闲重载、节点身份、配置和依赖核验。

补充视角搜索本身的独立修复和待完成实机验证见 `2026-10-23-supplement-view-search.md`。自动张爪参考交接与历史反馈不连续另有未完成记录，不以本次修改记为已解决。
