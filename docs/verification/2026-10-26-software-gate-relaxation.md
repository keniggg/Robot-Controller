# 2026-10-26 软件门限放宽与补充视角交接

当前状态：r17 修复已安装并重建，当前冻结源码完整声明范围与全套节点/上位机重启验收已完成。用户最新确认“已经对准了目标物”后，已执行一次有录制的抓取：完成补充观察位运动和数据确认，但在近场抓取路径阶段因候选预测轨迹的夹指/目标几何干涉被全部拒绝，未完成实物夹取。原生入口已验证恢复手动，录制已封口；正在用本次原始轨迹和几何数据继续定位，禁止把软件通过写成实物成功。

r16 验证历史：同一份冻结源码完整执行 681 文件范围，18,775 项中 18,742 通过、33 按既有条件跳过、0 失败；891.62 秒，8 worker，来源未变化。33 个测试体未执行，full_regression_passed=false 保持真实语义。原生逐 worker collection/阶段/隔离/来源重算一致；95 文件安装回执与离线发布已封口。这些结果不替代新 r17 源码的验证。

用户原话：“现在开始所有的硬门限制放松为原来的两倍，不要那么严格，阶段交接处不要严格的短时间限制”。

历史实机记录 `20261026T113131.238937Z_ab5cc43fa9294cbcbe096fe0139a5c98` 已完成补充视角运动，最终因 `NEAR_FIELD_ACCEPT_FAILED: ValueError: station_compute_wait_clock_or_deadline` 失败并回到手动，不能记为实物抓取成功。原始日志和录制保留。

## 交接修改

- 接触预览审计在第一次等待时保存旧帧的 identity 截止时间，后续有效帧仍受该旧短时间窗口限制。实机堆栈定位到合并的时钟/截止检查，但缺少异常时局部变量，因此该短窗口是由代码和再现支持的原因推断，不能称实机单条件确证。现在使用该阶段和会话的固定最早截止时间，并从原有 ROS / monotonic 时间对导出；有效新帧不能把阶段预算无限延期。
- 当前帧仍逐次验证来源、目标、控制所有权和时效。原帧无有效接替且身份到期时仍拒绝；不重写原始时间戳，不把缺失数据变成测量。
- 源帧时效上限和默认值 0.8 → 1.6 秒；各生产者和消费者统一引用 `runtime_gate_policy.py`。身份等待 5 → 10 秒；会话硬上限 600 → 1200 秒；采集重新确认上限 10 → 20 秒，默认 3 → 6 秒。显式配置的更短源帧时效仍受尊重。
- 接触/预抓取连续曲线几何检查计算预算 5 → 10 秒；候选预检预算 15 → 30 秒；等待 SDK 实测源 0.5 → 1 秒。保留原来的几何精度、细分和碰撞拒绝。
- 45 个明确的软件门限见下表：原 44 个时间/误差上限翻倍，命令探测最低准入值减半。采用固定覆盖配置，不在每次启动时继续乘 2。启动展开已核验只有列出的参数变化。

## 保留的约束

实际碰撞与连续轨迹检查、关节物理限位、速度/力/夹爪型号与开口映射、急停/手动控制、无效原始数据、缺失证据和来源/目标绑定继续执行。实测标定误差不是可任意放大的容差，保留原值。驱动反馈保护和温度约定未改；未下发关节失能命令。

独立 RGB-D 拍摄会话的自身时限、远端服务声明的协议/时限、硬件控制器的物理跟随约束不在这份软件覆盖配置中。

## 明确参数表

| 参数 | 原值 | 新值 |
|---|---:|---:|
| `/grasp/clear_view_reacquisition_search_budget_sec` | 25.0 | 50.0 |
| `/grasp/contact_endpoint_precision_service_timeout_sec` | 2.0 | 4.0 |
| `/grasp/final_visual_refine_post_move_confirm_timeout_sec` | 12.0 | 24.0 |
| `/grasp/final_visual_refine_service_timeout_sec` | 3.0 | 6.0 |
| `/grasp/final_visual_refine_timeout_sec` | 20.0 | 40.0 |
| `/grasp/motion_settle_timeout_sec` | 5.0 | 10.0 |
| `/grasp/near_field_replan_timeout_sec` | 90.0 | 180.0 |
| `/grasp/post_lift_visual_verification_timeout_sec` | 3.0 | 6.0 |
| `/grasp/timeout_sec` | 25.0 | 50.0 |
| `/grasp/unknown_observe_return_session_timeout_sec` | 600.0 | 1200.0 |
| `/grasp/visual_retarget_raw_max_age_sec` | 0.3 | 0.6 |
| `/grasp/visual_retarget_timeout_sec` | 2.0 | 4.0 |
| `/grasp_6d/plan_validity_sec` | 120.0 | 240.0 |
| `/grasp_6d/remote/perception_roi_max_age_sec` | 1.0 | 2.0 |
| `/grasp_6d/remote/planning_snapshot_max_age_sec` | 0.35 | 0.7 |
| `/grasp_6d/remote/planning_snapshot_timeout_sec` | 8.0 | 16.0 |
| `/grasp_6d/remote/result_max_age_sec` | 15.0 | 30.0 |
| `/grasp_6d/remote/runtime_execution_error_max_age_sec` | 180.0 | 360.0 |
| `/grasp_6d/remote/target_cloud_max_age_sec` | 1.0 | 2.0 |
| `/grasp_6d/remote/target_position_refine_max_age_sec` | 1.0 | 2.0 |
| `/grasp_6d/remote/timeout_sec` | 30.0 | 60.0 |
| `/grasp_6d/target_observation_validity_sec` | 8.0 | 16.0 |
| `/gui/grasp_flow_lock_max_age_sec` | 60 | 120 |
| `/gui/pregrasp_execute_max_age_sec` | 30 | 60 |
| `/gui/pregrasp_plan_timeout_sec` | 12 | 24 |
| `/robot/orientation_resolution_ik_timeout_sec` | 0.05 | 0.1 |
| `/robot/strict_execution_controller_sync_timeout_sec` | 2.0 | 4.0 |
| `/grasp/final_visual_refine_center_fallback_max_jitter_m` | 0.006 | 0.012 |
| `/grasp/final_visual_refine_post_move_confirm_max_jitter_m` | 0.006 | 0.012 |
| `/grasp/final_visual_refine_post_move_confirm_max_residual_m` | 0.006 | 0.012 |
| `/grasp/measured_endpoint_orientation_tolerance_deg` | 5.0 | 10.0 |
| `/grasp/measured_endpoint_position_tolerance_m` | 0.006 | 0.012 |
| `/grasp/near_field_planar_center_anchor_max_residual_m` | 0.003 | 0.006 |
| `/grasp/observation_reuse_position_tolerance_m` | 0.025 | 0.05 |
| `/grasp/post_lift_visual_height_tolerance_m` | 0.005 | 0.01 |
| `/grasp/post_lift_visual_max_planar_drift_m` | 0.04 | 0.08 |
| `/grasp/pregrasp_reached_tolerance_m` | 0.04 | 0.08 |
| `/grasp/unknown_measured_endpoint_position_tolerance_m` | 0.01 | 0.02 |
| `/grasp/visual_retarget_max_jitter_m` | 0.012 | 0.024 |
| `/grasp_6d/remote/replan_target_drift_m` | 0.025 | 0.05 |
| `/grasp_6d/target_max_drift_m` | 0.04 | 0.08 |
| `/unknown_perception/max_frame_age_sec` | 0.8 | 1.6 |
| `/unknown_perception/tf_wait_sec` | 0.4 | 0.8 |
| `/grasp/unknown_observe_return_requalification_timeout_sec` | 3.0 | 6.0 |
| `/alicia_d_driver_node/actuation_command_probe_min_delta_rad` | 0.02 | 0.01 |

## 验证与来源

定向结果：`/media/zhuyupei/SanStand/实验记录/Robot-Controller/ros_log/full_latest_gen41_restart_20261018T011222Z/gen58_resume_r1/observation_pose_fix/held_lattice_fix_r1/seed_wait_fix_r1/contact_feedback_fix_r1/actual_gen63_baseline_validation_20261023T041149Z/high_accuracy_grasp_r1/arrival_margin_repair_r1/integrated_relaxation_r11_targeted_r2/result.json`，9 文件、567 用例通过，实际 27.03 秒、8 worker。
新增实际回调链测试验证：跨过第一次帧身份截止时间仍可由连续有效源完成交接；固定阶段的 ROS / monotonic 截止仍拒绝；最终发布前仍调用新鲜物理检查，审计、计划原始字节与来源时间不变。
完整回归：`/media/zhuyupei/SanStand/实验记录/Robot-Controller/ros_log/full_latest_gen41_restart_20261018T011222Z/gen58_resume_r1/observation_pose_fix/held_lattice_fix_r1/seed_wait_fix_r1/contact_feedback_fix_r1/actual_gen63_baseline_validation_20261023T041149Z/high_accuracy_grasp_r1/arrival_margin_repair_r1/integrated_full_regression_r11`，已完成但未通过；原失败记录保留。
修改前逐文件原字节、SHA256、用户请求、参数表、启动展开、资源采样和停止回执：`/media/zhuyupei/SanStand/实验记录/Robot-Controller/ros_log/full_latest_gen41_restart_20261018T011222Z/gen58_resume_r1/observation_pose_fix/held_lattice_fix_r1/seed_wait_fix_r1/contact_feedback_fix_r1/actual_gen63_baseline_validation_20261023T041149Z/high_accuracy_grasp_r1/arrival_margin_repair_r1/integrated_failure_repair_r1/aligned_grasp_after_r10_powercycle_r1/gate_relaxation_r11`。
上述是软件验证；实物抓取结果待重启验收及新尝试记录。

## r12 独立审查补修

补齐位置最大 10 → 20 mm、角度最大 5 → 10°、会话 600 → 1200 秒的旧消费者上限，以及无下划线形式的 800000000 纳秒检查。预抓取 approach 的预测、候选选择、网关执行、Task 收件及报告标签全部统一 6 → 12 mm；连续碰撞检查保留。恢复父链裁剪时间 5 → 10 秒，相关三端容量 32 → 64。

主动阶段交接额外同步：final_refine 收件年龄 0.2 → 0.4 秒，observe_return active ACK 等待 0.5 → 1 秒，stage ACK 等待 1 → 2 秒（仍受固定会话截止约束），审计报告等待 3 → 6 秒。

18 文件补修及 SHA256：`/media/zhuyupei/SanStand/实验记录/Robot-Controller/ros_log/full_latest_gen41_restart_20261018T011222Z/gen58_resume_r1/observation_pose_fix/held_lattice_fix_r1/seed_wait_fix_r1/contact_feedback_fix_r1/actual_gen63_baseline_validation_20261023T041149Z/high_accuracy_grasp_r1/arrival_margin_repair_r1/integrated_failure_repair_r1/aligned_grasp_after_r10_powercycle_r1/gate_relaxation_r11/review_scope/gate_scope_readonly_20261026/r12_applied_manifest.json`；最终独立审查：`/media/zhuyupei/SanStand/实验记录/Robot-Controller/ros_log/full_latest_gen41_restart_20261018T011222Z/gen58_resume_r1/observation_pose_fix/held_lattice_fix_r1/seed_wait_fix_r1/contact_feedback_fix_r1/actual_gen63_baseline_validation_20261023T041149Z/high_accuracy_grasp_r1/arrival_margin_repair_r1/integrated_failure_repair_r1/aligned_grasp_after_r10_powercycle_r1/gate_relaxation_r11/review_handoff/r12_scope_review.json`。测试更新 43 文件并保留原件，新增/改名 23 个函数：`/media/zhuyupei/SanStand/实验记录/Robot-Controller/ros_log/full_latest_gen41_restart_20261018T011222Z/gen58_resume_r1/observation_pose_fix/held_lattice_fix_r1/seed_wait_fix_r1/contact_feedback_fix_r1/actual_gen63_baseline_validation_20261023T041149Z/high_accuracy_grasp_r1/arrival_margin_repair_r1/integrated_failure_repair_r1/aligned_grasp_after_r10_powercycle_r1/gate_relaxation_r11/review_regression/r12_test_changes.json`。

45 参数表记录的是配置变化，不代表每个参数在本次任务均被读取；center_fallback_max_jitter 的功能当前关闭，grasp/timeout_sec 也未确认当前 Task 有运行读者，不将它们表述为实测运行效果。

历史执行确认问题：首次 r10 bootstrap 因反馈超前重置导致 PENDING，实际已有运动；第二次原已 CONFIRMED，不能证明启动确认修复。当前保持生产 driver header/binary 原样，仅将启动参数 actuation_command_probe_min_delta_rad 从0.02减到0.01。原539事件回放与349条因果契约共353项通过；原参数仍复现PENDING，新参数仅在命令后0.386秒的真实同向0.003068 rad反馈后确认。receipt/stamp输入字节相同，不算两份独立数据；保持0.003实际响应、方向、所有权/epoch重置和1秒原截止。离线参数验证不等于本次实机成功。

## 最终配置与证据

45项配置已重新展开核对，无额外参数变化；3项原来未显式写ROS参数的值从原源码默认值核验。最终清单、安装前原字节、SHA256、三名Astra max审查及原始失败记录均在 /media/zhuyupei/SanStand/实验记录/Robot-Controller/ros_log/full_latest_gen41_restart_20261018T011222Z/gen58_resume_r1/observation_pose_fix/held_lattice_fix_r1/seed_wait_fix_r1/contact_feedback_fix_r1/actual_gen63_baseline_validation_20261023T041149Z/high_accuracy_grasp_r1/arrival_margin_repair_r1/integrated_failure_repair_r1/aligned_grasp_after_r10_powercycle_r1/gate_relaxation_r11。

录制器的被动观测RGB-D窗口也对齐会话1200秒、采集20秒，保持同一lease、固定原截止、来源及无运动授权。最后5文件116项通过，30.67秒；这116项属于最终完整回归的覆盖内容，不重复加为独立总数。真实几何测试用固定测试时钟隔离墙钟竞争，独立超时负例仍拒绝；派生几何输入明确标记，原始fixture未改，不将构造测试写成历史实物成功。

最终完整原生运行：/media/zhuyupei/SanStand/实验记录/Robot-Controller/ros_log/full_latest_gen41_restart_20261018T011222Z/gen58_resume_r1/observation_pose_fix/held_lattice_fix_r1/seed_wait_fix_r1/contact_feedback_fix_r1/actual_gen63_baseline_validation_20261023T041149Z/high_accuracy_grasp_r1/arrival_margin_repair_r1/integrated_full_regression_r16/result.json。不使用跨版本worker结果合成当前完整结论：独立审查发现旧import/exec审计未覆盖项目非执行文件读取，因此此次在全树冻结状态完整重跑。

资源：测试worker累计CPU 6546.08秒，平均7.34核；整机任务窗口平均8.11核，可用内存最低8.72GiB，I/O等待1.73%。整机与测试CPU口径分别记录，未声明单线程对比加速。新启动目录 /media/zhuyupei/SanStand/实验记录/Robot-Controller/ros_log/full_latest_gen41_restart_20261018T011222Z/gen58_resume_r1/observation_pose_fix/held_lattice_fix_r1/seed_wait_fix_r1/contact_feedback_fix_r1/actual_gen63_baseline_validation_20261023T041149Z/high_accuracy_grasp_r1/arrival_margin_repair_r1/integrated_failure_repair_r1/manual_full_restart_r16；抓取入口准备目录 /media/zhuyupei/SanStand/实验记录/Robot-Controller/ros_log/full_latest_gen41_restart_20261018T011222Z/gen58_resume_r1/observation_pose_fix/held_lattice_fix_r1/seed_wait_fix_r1/contact_feedback_fix_r1/actual_gen63_baseline_validation_20261023T041149Z/high_accuracy_grasp_r1/arrival_margin_repair_r1/integrated_failure_repair_r1/aligned_grasp_after_relaxed_r16，待启动验收通过后执行。


## r16 实机结果与 r17 恢复状态

- r16 启动验收通过，17 个节点及上位机已核验，45 项显式配置与当前驱动实例绑定。第一次入口因父 Python 未设置 PYTHONNOUSERSITE 而在授权/自动模式前拒绝，记录 `20261026T140235.913285Z_130e5048d1dc4aeb81bfa25b16ea2d93` 的原分类为 interrupted，不改成实物失败。
- 修正入口环境后的实际记录 `20261026T140846.062835Z_f8f3e1c2148444b7bdc7ef11f4652341` 在 49.09 秒结束，结果 failure / actuation bootstrap failed；尚未执行本次补充视角抓取，原生恢复手动已验证。录制封口，随后在手动、反馈稳定时停止节点，没有温度查询或关节失能命令。
- 同 epoch 原始重放显示：原驱动因反馈超前把所有命令基准改成 encoder，Joint3 固定偏差被当作新指令，而 Joint2 真正负向 SDK 位移及随后响应被漏认。真实 Joint2 指令累计 -0.010738 rad，24.97 ms 后有新同向 -0.003068 rad 响应，均早于原截止和 epoch 退休。单把 1 秒改成 2 秒仍无合法确认，不能作为修复结论。
- r17 将 SDK 已成功提交的命令起点与每轴测量起点分开，并核对成功写与反馈登记的同步。保持实测响应 0.003 rad、方向、原响应截止以及 owner/epoch 约束。隔离候选必须经真实记录、负例、正式 C++ 目标和当前源码回归验证后才安装并重启。
- 启动器支持新版本选择独立且不可变的 driver_build 回执，不改写历史构建记录。该两文件修改的原生隔离定向测试 101/101 通过、4.135 秒，来源未变；这不是新驱动或完整范围通过。
- 用户暂停后已恢复；重启后的抓取须等新的对准确认。当前远端配置健康/协议预检查通过，但尚未绑定新的运行节点，不能代替启动验收。


## r17 安装、重启和最新实机结果

r17/r2 修复将成功 SDK 命令基准与各轴测量基准分开；未准入轴改变命令方向时重建该轴的因果起点。成功写入后的提交时间在同一 actuation 锁中登记，发布与缓存使用相同时间；失败写入不生成成功证据。原 0.003 rad 真实响应阈值、方向、1 秒固定响应期限和 owner/epoch 约束保留。独立审查否决过的 r1 及旧夹具失败记录保留，未伪造为通过。

- 安装为 8 个源码/测试/构建配置文件及 1 个实际重建驱动。驱动 SHA256：8416b4b907f5a304c8bfd75693f8094026cb8c6d790e6c176f40b84f4cd02ccf；新 driver_build 独立保存，历史构建回执未改。
- 正式 C++ 四目标 180/180 通过；相关原生 Python 10 文件 752/752。当前源码完整声明范围 681 文件、18792 项，其中 18759 通过、33 既有条件跳过、0 失败。33 跳过的身份、原因和阶段与 r16 相同，full_regression_passed=false 仍保持；无跨版本拼接。完整运行耗时 838.414 秒，8 worker，来源未变化。
- 完整回归 worker 累计 CPU 6535.75 秒，平均 7.795 核；整机任务窗口平均 8.391 核，I/O 等待 1.312%，最低可用内存 8.517 GiB。两种口径分别记录，不声明单线程加速比。
- 17 节点及上位机重启完成。第一次验收遇用户对准时的关节变化而失败，该记录原样保留；收到最新对准声明后，同一批实例的只读验收通过，未再重启。45 显式参数、14 保护参数和 5 应缺失覆盖通过；远端地址及协议健康与本次节点实例绑定，并在任务前再次核验。
- 本次记录 20261027T025722.420198Z_a0172be7c28248558c3db1d8099f2af4，wrapper 到录制关闭 183.346 秒，原始结果 failure / NEAR_FIELD_NO_REACHABLE_CANDIDATE。补充观察位实测误差 10.6 mm / 1.85°，完成 qualified 交接；之后两个候选方向及各自四个调整方案在预测命令轨迹终点发生 left_finger/right_finger 与目标 OBB 干涉判定。此项是模型判断，是否代表真实干涉或保守误判正在核对。
- 近场 qualified 到失败约 93.4 秒。随后出现的 TARGET_LOST / station owner changed 属于释放任务后的收尾，不冒充首因。当前失败不证明延长时间或再放宽误差就能解决。
- 原生 manual_return_verified=true，最终关节窗口静止，录制 bag_closed=true，139 对补充观察 RGB-D 和 454 个关键帧保留。没有实物夹取成功证据。
- 真实性限制：本次开始前已在重启/用户对准期间 CONFIRMED；本次观察运动顺利不等于独立重做冷启动 bootstrap。原始 r16 同 epoch 回放与当前实机结果分别记录。

证据根目录为本页前述 arrival_margin_repair_r1：当前完整回归 integrated_full_regression_r17；离线发布 integrated_failure_repair_r1/current_offline_release_r17.json；重启 manual_full_restart_r17/acceptance_after_alignment_r1/result.json；本次入口 aligned_grasp_after_causal_r17_r1；修复/构建/审计 gate_relaxation_r11/actuation_causal_repair_r17。录制保存在 SanStand grasp_records 下的上述 record_id，当前未解决问题所需数据保持原样。


## r18 联合接触位置修复（已安装、完整回归封口、重启验收通过）

r17 原始失败已核对同一 epoch、SDK 反馈和命令来源。两个候选方向的原终点通过 CAD，但带实际偏差的预测命令终点触及参考夹爪模型与目标 OBB；不能仅凭已观测表面没有网格交点就删除未观测体积。近场 93.4 秒中约 75 秒用于 10 次接触预检、16,800 次状态有效性 RPC；最后拒绝时距离固定截止仍约 84.6 秒。主要失败不是阶段交接超时。

旧搜索把横向调整与高度调整分开，漏掉两者联合变化的可行域。r18 在原四个提议名额内加入受约束的三维平移提议，不改变目标、姿态、原始误差证据、碰撞余量及固定阶段截止。提议只改变搜索位置；新鲜 IK、SDK 量化、原高度检查、连续路径和全臂检查仍须逐项通过。原始诊断未通过来源校验时不得进入新提议，也不得退回高度搜索。优化器不可用或在自身有限预算内未求解时，合法输入可保留旧搜索。

审查还发现外部取消/超时可能被内部宽泛异常处理误转为候选失败；最终 v2 将原异常对象、类型和 traceback 传回全部调用层。旧 v1 的四项真实回调反例保留。首次新增测试使用旧夹具时，几何与计划时间戳不同而提前拒绝；修正夹具并执行真实 FrozenObservationScene 校验后 14/14 通过，没有放宽生产来源约束。原 193 项候选运行中的四项失败未改写为通过。

安装前独立验证为 126 项新模块测试、14 项接线测试和 179 项相关旧用例。6 组输入通过真实 IK、四种实际/命令及量化端点和原高度门：原两个方向、一个尺寸变化、两个不同开口和一个整体坐标/支撑方向变换。整体变换不冒称新的物体相对夹爪朝向验证。另有一个开口变化被量化后的原高度门拒绝，五个合成变化在原预算内保守回退；这些均不记作可抓取成功。

原始记录支持的 20 条离线构造曲线与真实历史 MoveIt 路径不同，不能证明完整历史路径、全臂环境或实物成功。v2 的两个提议向量与 v1 逐位相同，几何算法未变，未冒称重新执行这 20 条曲线。

安装前新鲜 20 帧反馈静止、GUI 手动确认、任务及轨迹均未激活；只停止 r17 绑定的两个 systemd 服务。精确安装 5 文件（2 生产、2 测试、1 最小原始数值夹具），SHA256 和原文件备份在 gate_relaxation_r11/joint_contact_placement_r18/installation_plan.json 及 installation_receipt.json。驱动二进制未变，无需重建。

安装后正式原生影响范围 30 文件、849/849 通过，0 跳过，耗时 63.733 秒、8 worker、来源未变。完整原生回归 integrated_full_regression_r18 已封口：683 文件、18932 项，18899 通过、33 既有条件跳过、0 失败；原 18792 项全部保留，新增 140 项。33 跳过的身份、阶段和原因与 r17 完全一致，full_regression_passed=false 如实保留。8 worker 实际耗时 743.404 秒，4220 来源保持冻结，较 r17 恰好为本次 5 文件变化，无跨版本拼接。


最终 worker 累计 CPU 5585.81 秒，平均 7.514 核；整机任务窗口平均约 8.20 核，I/O 等待约 1.55%，最低可用内存 8.342 GiB。整机采样与 worker 累计资源分开记录，不声明受控单线程加速。

r18 新发布为 integrated_failure_repair_r1/current_offline_release_r18.json（SHA256 fc7a63f0176b74260686ad033e8ba2bbaf14cab1491918af8348d33dc08f5d8b）。原生 plan→start→accept 均成功，新目录为 manual_full_restart_r18；17 节点、新 GUI 映射窗口、当前实例来源、真实 SDK 静止窗口、同步 RGB-D、控制器及当前远端预测服务绑定均验收通过。45 显式调整参数、14 保护/相关参数和 5 应缺失覆盖另经当前实例只读核验。驱动仍复用 r17 已核验构建；新 helper 的来源已绑定，不将手动启动冒称执行过该延迟导入模块。

r18 启动验收时保持手动模式，任务与轨迹均未激活，尚未再次开始抓取。启动时 actuation 为 PENDING:POSITIVE_ENABLE_REQUESTED；手动启动验收不等于方向响应确认或实物抓取成功。按用户“修复完成后重启，然后我移动机械臂对准”的顺序等待本次对准，不沿用 r17 已消费的对准确认，也不增加额外人工拍照。无温度查询、无关节失能。

最终修复/重启回执位于 gate_relaxation_r11/joint_contact_placement_r18/final_repair_restart_receipt.json；独立完整审查与最终清单位于同目录 native_full_review/review.json、final_manifest.json。旧候选失败、旧测试夹具失败及原始 r17 实物失败均保留。


## r18 最新实机结果：补充观察完成，近场候选未通过

收到用户新指令“已经重新对准了目标物，可以进行抓取任务”后，按当前17节点实例、r18 release及远端依赖绑定执行一次原生录制尝试。记录 `20261027T063621.347872Z_643671ef9ebf4ad1863a74450508153a`，wrapper至录制关闭281.550秒，结果明确为 failure / NEAR_FIELD_DIRECT_TIMEOUT；/grasp/state 与 StartGrasp 服务结果一致，不能把退出码或软件回归当作实物结果。无自动重试。

本次从 PENDING:POSITIVE_ENABLE_REQUESTED 入场，实际完成新的执行确认：同epoch1793081712813271991，Joint2 SDK命令累计−0.010737866 rad，阈值提交后37.386ms出现同向真实累计−0.009203885 rad响应，随后CONFIRMED；原0.01/0.003 rad、1秒响应契约保持。73条SDK与tracking按原stamp及6个关节逐值配对。此处是本次实际消息/状态时序观察，不冒称新执行了私有类重放。

补充视角实际误差10.7mm/1.97°，完成qualified交接；当前source持续续接，没有首次帧身份短时过期。近场约178.603秒内未选到严格可达候选，最后在原180秒phase内的candidate selection截止（phase deadline减2秒publication reserve）结束；全会话截止仍有约991秒余量。

四次联合helper均实际调用、input_valid=true、optimizer_success=true，但各9 evaluations后未产生合格提案，总耗时2.072秒，未耗尽单次2秒求解预算。各自保留旧lateral及3项height名额，共16次新鲜严格预检：lateral被左指/目标OBB门拒绝，height多被预测命令终点右指/目标OBB门拒绝，最后一次遇原选择截止。以上是CAD与保守目标OBB的模型判断，不冒称已证实实物碰撞。

单个冻结输入的原算法诊断重现9eval/nit2：名义左指与预测命令右指的最小CAD余量平衡在约−0.670mm；原高度门仍通过、支撑余量仍大于8.56mm。空height interval猜想已被实际trace否定。当前估计目标尺寸约85.734×40.732×23.335mm、schema3 regular_box_model_inference证据；旧离线代表记录为80.900×32.562×23.282mm、schema2 measured证据，姿态和跟随偏差也变化。该局部结果不能证明整个允许范围无可行位置；当前未解决项是对这类输入确定可行域与搜索遗漏，再决定必要修复，不能通过删碰撞余量或固定本次物体尺寸放行。

性能：16次串行precheck RPC共109.243秒，占近场61.17%；至少26428次逐点状态有效性请求。near-field三个规划进程平均约1.172核，17在线节点约4.484核，整机约5.740核，口径分别记录。远端transport约1.685秒，不能把其他本地CPU计算/消息阻塞全部归为远端等待，也不能以延长截止替代候选可行性证据。

原生恢复手动已验证：同epoch、GUI确认、router inactive、无活动轨迹、真实反馈窗口跨度全0，最终执行确认状态CONFIRMED。record bag_closed=true，675关键帧、137对补充RGB-D保留；没有接触执行或实物夹持成功证据。生产来源未修改，未发新的抓取、重启、温度查询或关节失能命令。

本次请求、资源与独立审查根目录：integrated_failure_repair_r1/aligned_grasp_after_joint_r18_r1；最小终局回执 verified_terminal_outcome.json；几何单输入诊断 review_geometry/single_input_probe_002.json；执行确认因果观察 review_handoff/bootstrap_causal_observation.json。原始bag、原消息和原失败分类继续保护，后续修复以本次冻结输入为必要代表数据。
