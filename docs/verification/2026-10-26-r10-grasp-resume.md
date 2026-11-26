# 2026-10-26 r10 修复验收与抓取续行

用户授权继续修复，完成后重启各节点和上位机并执行抓取；无需额外现场拍照。用户随后确认已对准并离开运动范围。以下记录区分离线验证、执行确认和实物抓取结果。

## 已完成的修复与离线验证

- 既有 r4 观察任务/原始误差边界及被动 MoveGroup 录制修复共 16 文件（11 生产、5 测试）已按安装回执逐文件校验。无效原始误差不能由新分支生成目标；实算零值与缺失数据继续区分。
- 原 r10 完整声明范围：680 文件，18625 passed、33 skipped、1 failed，745.44 秒，8 worker。原失败及全部原始回执保留。
- 唯一失败测试把历史 5 秒计算超时当成几何拒绝。生产几何检查/5 秒预算未改。测试将几何证明与超时负例分开：4 份曲线几何、8 个确定超时拒绝、4 份原始碰撞拒绝；8 个相关文件共 239 项通过，36.19 秒。
- 上轮回归后主机重启，70 份外部输入仅 inode 发生变化。读取这些输入的 23 文件、661 项以 8 worker 重新验证全部通过，120.54 秒。
- 用未修改的原生 reconcile 函数重新核对原始工作器的收集、setup/call/teardown、沙箱、实际导入源码和外部输入；保留 649 个原工作器、替换 31 个工作器。最终 680 文件，**18638 passed / 33 skipped / 0 failed**，4212 个源码条目。33 个跳过测试体未执行，故 `full_regression_passed=false`，`offline_scope_complete=true`。
- 原完整运行测试 CPU 总计 5804.89 秒，平均 7.79 核；整台 VM 平均约 8.25 核忙碌，可用内存最低 8.93 GiB，I/O wait 约 1.41%。这是本地实测，不包含远端 GPU 用量。
- 最终发布：[r10 release](/media/zhuyupei/SanStand/实验记录/Robot-Controller/ros_log/full_latest_gen41_restart_20261018T011222Z/gen58_resume_r1/observation_pose_fix/held_lattice_fix_r1/seed_wait_fix_r1/contact_feedback_fix_r1/actual_gen63_baseline_validation_20261023T041149Z/high_accuracy_grasp_r1/arrival_margin_repair_r1/integrated_failure_repair_r1/current_offline_release_r10.json)。
- 完整来源与用例汇总：[合并回归结果](/media/zhuyupei/SanStand/实验记录/Robot-Controller/ros_log/full_latest_gen41_restart_20261018T011222Z/gen58_resume_r1/observation_pose_fix/held_lattice_fix_r1/seed_wait_fix_r1/contact_feedback_fix_r1/actual_gen63_baseline_validation_20261023T041149Z/high_accuracy_grasp_r1/arrival_margin_repair_r1/integrated_full_regression_r10_reconciled_r1/result.json)。
- 测试修正、重挂载输入复核及发布回执：[r10 closeout](/media/zhuyupei/SanStand/实验记录/Robot-Controller/ros_log/full_latest_gen41_restart_20261018T011222Z/gen58_resume_r1/observation_pose_fix/held_lattice_fix_r1/seed_wait_fix_r1/contact_feedback_fix_r1/actual_gen63_baseline_validation_20261023T041149Z/high_accuracy_grasp_r1/arrival_margin_repair_r1/integrated_failure_repair_r1/aligned_grasp_after_r9_r1/r10_fixture_closeout_r1)。

## 新实例启动及第一次尝试

原生 `tools/full_stack_start.py plan/start/accept` 已完成。17 个持久节点、GUI 映射窗口、双控制器、20 帧本 epoch 真实静止反馈、新鲜同步 RGB-D、模型/手眼及当前远端协议 3 服务全部通过。当前相机实际应用 high_accuracy，保留 stationary_temporal 与 regional_stationary。

手动启动时执行确认仍为 PENDING；手动启动验收本身没有赋予自动运动权限。原生录制抓取入口重新核验当前服务和控制状态后，执行有界观察前缀。

第一次录制：`20261026T111612.478266Z_e975066fe5e74535b5c90f5b9a5bf8fb`。结果为 **failure / actuation bootstrap failed**，控制器前缀 action 返回成功，但驱动状态仍是 `PENDING:COMMAND_SYNCHRONIZED`，未进入夹持。原生流程已验证恢复手动、任务/轨迹静止并封口录制。

离线记录显示 SDK 已发送最大约 0.02454 rad 的关节变化，真实第 5 关节反馈变化约 0.02761 rad；因此不能称为“关节完全没有响应”。原始命令/反馈重放重现确认窗口因提前反馈而重置、最终仍 PENDING。当前原因分析仅覆盖执行确认逻辑，不证明历史实物成功。

诊断候选只在项目 `.runtime/actuation_bootstrap_response_r11/`，**未安装**；首版量化边界/保持窗口候选仍未通过原始重放，不是修复成功。生产驱动继续为已核验 r10 版本。

- [启动验收](/media/zhuyupei/SanStand/实验记录/Robot-Controller/ros_log/full_latest_gen41_restart_20261018T011222Z/gen58_resume_r1/observation_pose_fix/held_lattice_fix_r1/seed_wait_fix_r1/contact_feedback_fix_r1/actual_gen63_baseline_validation_20261023T041149Z/high_accuracy_grasp_r1/arrival_margin_repair_r1/integrated_failure_repair_r1/manual_full_restart_r10/acceptance/result.json)
- [第一次尝试及手动返回](/media/zhuyupei/SanStand/实验记录/Robot-Controller/ros_log/full_latest_gen41_restart_20261018T011222Z/gen58_resume_r1/observation_pose_fix/held_lattice_fix_r1/seed_wait_fix_r1/contact_feedback_fix_r1/actual_gen63_baseline_validation_20261023T041149Z/high_accuracy_grasp_r1/arrival_margin_repair_r1/integrated_failure_repair_r1/aligned_grasp_after_r10_r1)
- [命令/真实反馈摘要](/media/zhuyupei/SanStand/实验记录/Robot-Controller/ros_log/full_latest_gen41_restart_20261018T011222Z/gen58_resume_r1/observation_pose_fix/held_lattice_fix_r1/seed_wait_fix_r1/contact_feedback_fix_r1/actual_gen63_baseline_validation_20261023T041149Z/high_accuracy_grasp_r1/arrival_margin_repair_r1/integrated_failure_repair_r1/aligned_grasp_after_r10_r1/actuation_response_evidence.json)
- [确认窗口离线重放](/media/zhuyupei/SanStand/实验记录/Robot-Controller/ros_log/full_latest_gen41_restart_20261018T011222Z/gen58_resume_r1/observation_pose_fix/held_lattice_fix_r1/seed_wait_fix_r1/contact_feedback_fix_r1/actual_gen63_baseline_validation_20261023T041149Z/high_accuracy_grasp_r1/arrival_margin_repair_r1/integrated_failure_repair_r1/aligned_grasp_after_r10_r1/actuation_bootstrap_replay_r1)

## 用户重启电源后的第二次尝试

用户说“我重新启动下机械臂电源”，期间未启动新动作；随后明确“已经对准了目标物，进行抓取任务”。

使用原生验收函数为当前连接建立新的验收记录，未复用旧 epoch 反馈。新控制 epoch 为 `1793014077693508352`；当前执行确认 **CONFIRMED:MEASURED_DIRECTIONAL_RESPONSE**，真实反馈静止、双控制器和远端实例绑定检查通过。

新的录制抓取已按该次用户指令启动。结果尚待录制与手动返回封口，不预记成功。

- [电源重启后验收](/media/zhuyupei/SanStand/实验记录/Robot-Controller/ros_log/full_latest_gen41_restart_20261018T011222Z/gen58_resume_r1/observation_pose_fix/held_lattice_fix_r1/seed_wait_fix_r1/contact_feedback_fix_r1/actual_gen63_baseline_validation_20261023T041149Z/high_accuracy_grasp_r1/arrival_margin_repair_r1/integrated_failure_repair_r1/manual_full_restart_r10/acceptance_after_powercycle_r1/result.json)
- [第二次尝试](/media/zhuyupei/SanStand/实验记录/Robot-Controller/ros_log/full_latest_gen41_restart_20261018T011222Z/gen58_resume_r1/observation_pose_fix/held_lattice_fix_r1/seed_wait_fix_r1/contact_feedback_fix_r1/actual_gen63_baseline_validation_20261023T041149Z/high_accuracy_grasp_r1/arrival_margin_repair_r1/integrated_failure_repair_r1/aligned_grasp_after_r10_powercycle_r1)

## 保留事项

执行确认窗口的提前反馈行为保留为未解决问题；电源重启后确认通过不等于软件修复已验证。后续只接受真实任务与夹持结果。所有实验、日志、原始录制和审计直接保存在 SanStand；通用上传/删除关闭，未查询温度，未发送关节失能命令。



2026-10-26 更新：断电重启后验收通过的第二次尝试已封口，151.37 秒，补充视角运动后在近场交接失败：station_compute_wait_clock_or_deadline。已核验恢复手动，未确认实物夹持成功。用户随后要求软件门限放宽两倍及减少阶段交接短时限；执行记录见 2026-10-26-software-gate-relaxation.md。
