**当前状态：继续离线修复，尚未重启或开始新实机尝试。**

用户最新明确“继续处理吧，先不暂停”，并要求修复完成后重启各节点与上位机，再执行抓取。系统已重启，当前没有旧 ROS/上位机实例，旧 r9 验收仅为历史证据。串口、D405 枚举和远端健康的只读预备检查通过；新实例验收尚未进行。

已审但尚未安装：负结果诊断补记修复（198 项定向/影响测试通过），以及原 MoveGroup 目标/结果被动录制修复（66 项通过）。它们分别解决失败证据被来源时效异常挡住、规划失败发生在控制器动作之前却未记录精确目标的问题，不等于观察规划根因已全部解决。

REC4 原 5 帧已恢复；同运行依赖环境重建的几何与原发布值匹配，原算法重放仍无候选。7 个方向逐项原门对照也未找到有效端点，不能仅将失败归因于方向排序，更不能认定目标物不可抓。已确认策略把 3 mm 支撑避碰余量带入了预测信息增益要求。

反事实只将预测任务目标取自原同源 profile 的 contact_overlap_requirement_m（本次 2 mm），保留原光学侧面、实际配准、新信息、碰撞与到位误差要求，原 2 秒预算内得到 4 个端点。4 条原起点到这些端点的合成关节曲线也通过原连续夹爪/目标/支撑几何门。这不是实际 MoveIt 整臂轨迹、运动授权或实物抓取成功；预测投影增益也不证明实际接触带已经足够。

当前正在把“预测任务目标”显式接入已有冻结来源、候选排序及最终方案审查，保持原真实接触认证。待完成候选测试与独立审查后安装，按新实测资源预算进行最多 8 worker 的完整回归，然后原生手动启动/验收。开始新运动前需当前工作区就绪确认，无需额外拍摄现场。high_accuracy 继续使用，saved_baseline 保留不用。

当前恢复记录：/media/zhuyupei/SanStand/实验记录/Robot-Controller/ros_log/full_latest_gen41_restart_20261018T011222Z/gen58_resume_r1/observation_pose_fix/held_lattice_fix_r1/seed_wait_fix_r1/contact_feedback_fix_r1/actual_gen63_baseline_validation_20261023T041149Z/high_accuracy_grasp_r1/arrival_margin_repair_r1/integrated_failure_repair_r1/aligned_grasp_after_r9_r1/resume_20261026_r1/state.json

**以下为历史记录，各段“当前/尚未”等仅对应其原时间。**

**当前：r9 离线核验与节点/上位机重启完成；REC4 初始观察位规划失败，继续定位。**

更新时间 2026-10-25T08:12:01.109757+00:00。用户取消暂停，重启后再次确认“已对准并已离开，可以开始”。唯一 REC4 已封口 failure：NO_FRESH_MODE_PREVIEW；未调用 /grasp/start、没有本轮运动或实物成功，原授权记录确认 restored_manual / manual_return_verified=true，已告知可回桌边。后续不自动重试。

当前 680 文件、4,212 项来源的离线组成已独立核验：18,493 唯一用例 = 18,460 passed + 33 原有 skipped，0 剩余失败。组成保留 r9_r2 的 679 个完整文件结果，加唯一测试夹具迁移后的 16/16 整文件补跑。原 r9/r9_r2 失败结果不改；offline_scope_complete=true，因跳过仍保持 full_regression_passed=false。此前四个重型文件 69/69 在原 300 秒预算内通过。r9_r2 原耗时 1136.093 秒，测试平均 5.691 核、主机 9.040/12 核；上限仍 8，本轮按负载用 6 worker。

已修复并离线验证：CAD 原 15 个方向未证分离导致的保守误拒绝；前端盒与后续 CAD 的几何衔接；本轮初版在几何路径读取 ROS 参数的错误。模型采用原配置暂存/原子提交快照。保留原碰撞余量、关节限制和连续运动检查。历史错误拒绝预期按独立几何证明迁移，真实碰撞/未支持模型负例保留。生产观察高度尚未调整；有限升高端点通过不等于完整路径或后续抓取已通过。

r9 原生手动重启验收通过：17 节点身份、源代码/缓存、控制器、连续反馈、相机流及当前节点所依赖远端预测服务均核验。high_accuracy / 15 fps、静止时域与区域功能启用已核，saved_baseline 保留不用。启动验收本身不代表运动确认或抓取成功。

REC4 新的未解决问题：初始静态候选未通过后，补充观察位 MoveIt 持续出现 -6 / unable to sample valid goal states，原 1 秒单次预算和 300 秒预览等待结束；多个快照耗尽原规划余量。不是本轮进入补充到位后的接触扫掠再失败，不能记 CAD 修复已实机通过，更不能认定物体不可抓。原袋未录 /move_group/goal/result 或规划场景，日志姿态仅三位小数；缺少精确历史目标/场景不能伪造。正在以原记录和明确标注的当前只读 FK/IK/碰撞快照分辨算法、IK、碰撞和衔接原因；不修改参数、不增加时限。

REC4 预览等待窗口约 310.277 秒，主机平均 4.519 核、在线 core 3.651 核，覆盖约 99.677%；没有实际抓取 task 窗口。资源采样在 wrapper 前准备，但 wrapper/recorder owner 绑定晚约 50.59 秒，早期归因缺口保留。原 bag 约 3.414 GB；任务结束后的关闭/逐文件 SHA 读盘不记为任务计算。SanStand 最新约 31.12 GiB，已审清理清单耗尽，60/80 GiB 目标未达，本轮未扩大清理范围或上传。

[详细证据路径与 SHA](/media/zhuyupei/SanStand/实验记录/Robot-Controller/ros_log/full_latest_gen41_restart_20261018T011222Z/gen58_resume_r1/observation_pose_fix/held_lattice_fix_r1/seed_wait_fix_r1/contact_feedback_fix_r1/actual_gen63_baseline_validation_20261023T041149Z/high_accuracy_grasp_r1/arrival_margin_repair_r1/integrated_failure_repair_r1/aligned_grasp_after_r9_r1/documentation_checkpoint_r1/evidence_index.json)；[r9 发布](/media/zhuyupei/SanStand/实验记录/Robot-Controller/ros_log/full_latest_gen41_restart_20261018T011222Z/gen58_resume_r1/observation_pose_fix/held_lattice_fix_r1/seed_wait_fix_r1/contact_feedback_fix_r1/actual_gen63_baseline_validation_20261023T041149Z/high_accuracy_grasp_r1/arrival_margin_repair_r1/integrated_failure_repair_r1/current_offline_release_r9.json)；[本轮原始结果](/media/zhuyupei/SanStand/实验记录/Robot-Controller/grasp_records/20261025T075341.300512Z_4b42507b55cc44719aefc6d2e97d7d6b/manifest.json)。

**以下是此前时点的原文，“当前/正在/尚未”等仅对应其原记录时间，后续状态以上文为准。**

**当前进度：正在验证最终源码，尚未重启上线**

更新时间：2026-10-25T07:05:25.288559+00:00。用户短暂要求暂停后，已明确“不暂停了，继续处理”。本轮只进行了离线修复与验证，没有新增抓取、拍摄现场、查询机械臂温度或关节失能。现有实例仍为 r8 的手动启动实例；源文件更新不能记作运行节点已加载新版本。

| 问题 | 分类与证据 | 处理与当前结论 |
| --- | --- | --- |
| REC3 候选全部被扫掠检查拒绝 | 算法保守误拒绝。原 CAD 仅尝试 15 个外接盒方向，未找到分离轴不等于相交；3 个原横向提案完整原顶点加原 0.6 mm 各轴余量分别证明约 1.92、1.08、1.94 mm 间隙。 | 原 15 轴保留为快速路径，未定时再生成完整凸包候选方向，最终仍由全部原顶点复证。没有缩小模型、目标或余量。 |
| 前端与后续 CAD 语义不同 | 程序衔接错误。前端用外接盒重叠提前拒绝；旧“必碰”优化也只证明旧盒规则必拒。 | 前端和连续路径共用目标碰撞几何。已验证 CAD 指体不再由旧盒声称必碰；掌部、支撑面及未支持模型的保守规则保留。两条真实融合面四姿态完整物理链通过，约 0.286 秒/条。 |
| 本轮初版把 ROS 参数读取放进几何计算 | 本次新增接线错误，隔离测试阻断了外部访问，没有突破隔离。 | XML 移入原有配置暂存/原子提交阶段；五处几何入口读取同一份提交值，原 strict 实时模型校验保留。原 7 文件加新增 20 用例共 700/700 通过。 |
| 三处历史测试把原拒绝当作真实碰撞 | 测试预期过时，不能直接删除拒绝断言。 | 分别对原 wire/同 IK 端点做独立全顶点证明；新增/保留有未 padding 原 mesh union 顶点进入目标 OBB 的负例。两个后续修测文件 59/59 通过；原命令拒绝和完整连续检查仍保留。 |
| 第一轮完整 r9 的四个重型文件超时 | 验证资源/预算问题尚在受控复核。原 300 秒进程预算未改；已观测到持续 CPU 计算和内存等待，不能称纯排队，也不能据此断言是 CAD 回退变慢。 | 原失败保留。最终源码完整回归使用 6 个 worker，用户上限仍为 8；源码、预算、用例与隔离按原规则冻结。 |
| 补充观察位能否升高 | 视角/姿态选择问题，与最后接触几何需要分开验证。固定朝向升高约 3.56/7.12/14.24 mm 通过原最终端点门，但未满足生成器额外数值偏好；原 5 个较高候选有限 IK 未找到解，不构成全局不可达证明。 | 尚未改变生产观察高度，也未证明这些更高姿态的完整路径或后续抓取。当前先修已证实的几何误拒绝，不把可抓物体归为不可抓。 |

连续几何证据只覆盖所声明的冻结输入：两条横向提案的重建接触段和新增诊断连接共 8 条名义/补偿曲线通过，单次 0.555–1.627 秒，保持原 5 秒预算；并非原历史 MoveIt 全轨迹重放，也不代替整臂路径、当次反馈或实物夹持。

原完整 r9 结果为 680 之前的 **679 文件、18,473 用例：18,319 passed + 33 skipped + 121 失败或未完成**，13 个坏文件，原结果保持 failed。它不是最终源码的通过结论。现正在运行 `integrated_full_regression_r9_r2`，**680 文件、4,212 项冻结来源、6 worker（上限 8）**；结果尚未产生。新采样器直接由启动器在取得 runner PID 后启动，首样本较 runner Popen 前时刻晚约 0.083 秒，早于测试派发；先前采样缺口仍单独保留，不补造数据。

本轮证据根目录：`/media/zhuyupei/SanStand/实验记录/Robot-Controller/ros_log/full_latest_gen41_restart_20261018T011222Z/gen58_resume_r1/observation_pose_fix/held_lattice_fix_r1/seed_wait_fix_r1/contact_feedback_fix_r1/actual_gen63_baseline_validation_20261023T041149Z/high_accuracy_grasp_r1/arrival_margin_repair_r1/integrated_failure_repair_r1/aligned_grasp_after_r8_r1`。精确路径与 SHA 索引见同目录 `integrated_cad_fix_r1/documentation_checkpoint_r1/evidence_index.json`。后续须完成当前源码范围验收、独立审查和原生手动全重启；之后实机任务需当次就绪确认（之前已告知可回桌边），无需额外拍照。`high_accuracy` 继续使用，`saved_baseline` 保留不用。

**以下保留此前暂停截点及更早历史，历史“当前/尚未”等用语仅对应各自记录时间。**

**补充视角抓取综合修复与验证**

当前工作状态：**PAUSED（用户明确“先暂停”）**，记录时间 2026-10-25T04:26:59.272366+00:00。REC3 `20261025T035619.843233Z_79e189356272423ea4075b635234f724` 已于 **2026-10-25T03:59:17.342979Z** 封口，原结果 **failure**：`NEAR_FIELD_DIRECT_TIMEOUT: shared near-field phase deadline consumed before a strictly reachable candidate was selected`；`manual_return_verified=true`、`restored_manual`。主代理已告知本轮结束、可回桌边。当前等待用户恢复，不自动重试。

r8 有明确来源组成的离线范围核验已经通过：**18,276 唯一用例 = 18,243 passed + 33 原有 skipped**，674 份完整文件回执；`offline_scope_complete=true`，**`full_regression_passed=false`**，并非一次连续全绿。原 r8 的失败、三次完整文件补跑和唯一 GUI 测试夹具来源差异均保留。新节点和 GUI 已按手动全重启验收加载该版本，high_accuracy / 15 fps 及静止时域、区域功能已核对。离线 release 的 `runtime_loaded=false` 是其创建时的历史状态，原回执不改写；后续加载由新启动验收另证。见 [r8 独立组成审查](/media/zhuyupei/SanStand/实验记录/Robot-Controller/ros_log/full_latest_gen41_restart_20261018T011222Z/gen58_resume_r1/observation_pose_fix/held_lattice_fix_r1/seed_wait_fix_r1/contact_feedback_fix_r1/actual_gen63_baseline_validation_20261023T041149Z/high_accuracy_grasp_r1/arrival_margin_repair_r1/integrated_failure_repair_r1/offline_resume_astra_max_r1/r8_independent_final_review/review_summary.json)、[r8 发布记录](/media/zhuyupei/SanStand/实验记录/Robot-Controller/ros_log/full_latest_gen41_restart_20261018T011222Z/gen58_resume_r1/observation_pose_fix/held_lattice_fix_r1/seed_wait_fix_r1/contact_feedback_fix_r1/actual_gen63_baseline_validation_20261023T041149Z/high_accuracy_grasp_r1/arrival_margin_repair_r1/integrated_failure_repair_r1/current_offline_release_r8.json)、[新实例手动验收](/media/zhuyupei/SanStand/实验记录/Robot-Controller/ros_log/full_latest_gen41_restart_20261018T011222Z/gen58_resume_r1/observation_pose_fix/held_lattice_fix_r1/seed_wait_fix_r1/contact_feedback_fix_r1/actual_gen63_baseline_validation_20261023T041149Z/high_accuracy_grasp_r1/arrival_margin_repair_r1/integrated_failure_repair_r1/offline_resume_astra_max_r1/manual_full_restart_r8/acceptance/result.json)及 [新实例 high_accuracy 核验](/media/zhuyupei/SanStand/实验记录/Robot-Controller/ros_log/full_latest_gen41_restart_20261018T011222Z/gen58_resume_r1/observation_pose_fix/held_lattice_fix_r1/seed_wait_fix_r1/contact_feedback_fix_r1/actual_gen63_baseline_validation_20261023T041149Z/high_accuracy_grasp_r1/arrival_margin_repair_r1/integrated_failure_repair_r1/offline_resume_astra_max_r1/manual_full_restart_r8/live_high_accuracy.json)。

REC3 经新一轮用户就绪授权，远端前检、预热、自动 ACK 和任务启动均已发生；任务活跃 **130.894114 秒**，两次观测相关 arm 动作均 status=3 / error_code=0，最终在严格近场候选选择前停止。**prepared publication 修复虽然已经加载，本轮仍未完成其对应分支的实机验证，也没有实物夹持成功结论。** 当前新 AABB/CAD 差异尚待复现和确认；`original_kernel_replay_r1` 已运行结束但结果尚未分析。暂停时 r8 生产源码仍未改动，当前代表记录继续保留。见 [REC3 封口核验](/media/zhuyupei/SanStand/实验记录/Robot-Controller/ros_log/full_latest_gen41_restart_20261018T011222Z/gen58_resume_r1/observation_pose_fix/held_lattice_fix_r1/seed_wait_fix_r1/contact_feedback_fix_r1/actual_gen63_baseline_validation_20261023T041149Z/high_accuracy_grasp_r1/arrival_margin_repair_r1/integrated_failure_repair_r1/aligned_grasp_after_r8_r1/rec3_closed_attempt_summary_r1.json)。

REC3 资源采样由文档/资源子代理准备及启动过晚，较 `authorization.started_ns` 晚 **161.280498 秒**；这是采样流程缺口。15 个样本只与任务末尾重叠 **1.397790 秒**，其中完整样本间隔仅 **1.001062 秒（任务的 0.7648%）**。因此不能报告整轮 CPU 核数、内存/IO 表现或据此判断规划瓶颈，收尾录制和手动恢复负载不能充作抓取负载。原采样和缺测责任保存在 [REC3 资源覆盖回执](/media/zhuyupei/SanStand/实验记录/Robot-Controller/ros_log/full_latest_gen41_restart_20261018T011222Z/gen58_resume_r1/observation_pose_fix/held_lattice_fix_r1/seed_wait_fix_r1/contact_feedback_fix_r1/actual_gen63_baseline_validation_20261023T041149Z/high_accuracy_grasp_r1/arrival_margin_repair_r1/integrated_failure_repair_r1/aligned_grasp_after_r8_r1/rec3_resource_coverage_review_r1.json)。下一轮“先 READY 再启动原 wrapper”的外盘采样脚本及 15 项纯解析/绑定检查已经准备，**尚未启动，暂停后不继续开发或验证**；说明见 [采样准备说明](/media/zhuyupei/SanStand/实验记录/Robot-Controller/ros_log/full_latest_gen41_restart_20261018T011222Z/gen58_resume_r1/observation_pose_fix/held_lattice_fix_r1/seed_wait_fix_r1/contact_feedback_fix_r1/actual_gen63_baseline_validation_20261023T041149Z/high_accuracy_grasp_r1/arrival_margin_repair_r1/integrated_failure_repair_r1/aligned_grasp_after_r8_r1/resource_sampler_ready_first_r1/README.md)。

SanStand 本次最小收尾快照为 **41.257568359 GiB（44299976704 字节）**，运行日志可能继续写入。已审核有限清理清单仍耗尽，未达到原 60 GiB 目标，本轮没有新增清理或上传；旧问题索引、存储操作文档和已封口数据库/回执保持原状。见 [空间快照](/media/zhuyupei/SanStand/实验记录/Robot-Controller/ros_log/full_latest_gen41_restart_20261018T011222Z/gen58_resume_r1/observation_pose_fix/held_lattice_fix_r1/seed_wait_fix_r1/contact_feedback_fix_r1/actual_gen63_baseline_validation_20261023T041149Z/high_accuracy_grasp_r1/arrival_margin_repair_r1/integrated_failure_repair_r1/aligned_grasp_after_r8_r1/paused_documentation_checkpoint_r1/free_space_snapshot.json)。恢复入口为 [PAUSED.md](/media/zhuyupei/SanStand/实验记录/Robot-Controller/ros_log/full_latest_gen41_restart_20261018T011222Z/gen58_resume_r1/observation_pose_fix/held_lattice_fix_r1/seed_wait_fix_r1/contact_feedback_fix_r1/actual_gen63_baseline_validation_20261023T041149Z/high_accuracy_grasp_r1/arrival_margin_repair_r1/integrated_failure_repair_r1/aligned_grasp_after_r8_r1/PAUSED.md) 与 [pause_state.json](/media/zhuyupei/SanStand/实验记录/Robot-Controller/ros_log/full_latest_gen41_restart_20261018T011222Z/gen58_resume_r1/observation_pose_fix/held_lattice_fix_r1/seed_wait_fix_r1/contact_feedback_fix_r1/actual_gen63_baseline_validation_20261023T041149Z/high_accuracy_grasp_r1/arrival_margin_repair_r1/integrated_failure_repair_r1/aligned_grasp_after_r8_r1/pause_state.json)；恢复后先读取这两份状态和未分析产物，再继续根因复现及文档完整合并。

**以下为此前已封存的阶段记录；当时的“当前/待办”以其时间截点为准，暂停现状见文首。**

**2026-10-24 PDT：首次前检拒绝、入口修复及第二次尝试封口**

[control 恢复回执](/media/zhuyupei/SanStand/实验记录/Robot-Controller/ros_log/full_latest_gen41_restart_20261018T011222Z/gen58_resume_r1/observation_pose_fix/held_lattice_fix_r1/seed_wait_fix_r1/contact_feedback_fix_r1/actual_gen63_baseline_validation_20261023T041149Z/high_accuracy_grasp_r1/arrival_margin_repair_r1/integrated_failure_repair_r1/aligned_grasp_after_r7_r1/control_resume_result.json)将原 paused/revision 70 更新为 active/revision 71；[同实例重新绑定结果](/media/zhuyupei/SanStand/实验记录/Robot-Controller/ros_log/full_latest_gen41_restart_20261018T011222Z/gen58_resume_r1/observation_pose_fix/held_lattice_fix_r1/seed_wait_fix_r1/contact_feedback_fix_r1/actual_gen63_baseline_validation_20261023T041149Z/high_accuracy_grasp_r1/arrival_margin_repair_r1/integrated_failure_repair_r1/aligned_grasp_after_r7_r1/rebind_observe_r1/result.json)核对原 17 个持久节点、GUI、当前 control 与远端依赖，通过时没有重启节点、切换模式或发送运动。该重新绑定本身没有运行原 `Session.preflight`，后续入口仍须执行原前检。

第一次记录 `20261025T021139.467163Z_f4558c18e3f24d9dab661cf4a9070faf` 的入口报 `MANUAL_RETURN_BLOCKED: epoch receive state stale`，在 `Session.preflight` 首次边界观察处停止；未到自动 ACK、预热、选择或任务启动。录制按原 600 秒期限自然结束，wrapper 退出 1、recorder 退出 0，manifest 已封口但原结果为 `unknown`（未观察到实际任务结果），不能改成抓取算法失败。收尾 `manual_return_verified=true`、`already_manual`，没有再次发出手动请求。独立整理见[第一次记录核验汇总](/media/zhuyupei/SanStand/实验记录/Robot-Controller/ros_log/full_latest_gen41_restart_20261018T011222Z/gen58_resume_r1/observation_pose_fix/held_lattice_fix_r1/seed_wait_fix_r1/contact_feedback_fix_r1/actual_gen63_baseline_validation_20261023T041149Z/high_accuracy_grasp_r1/arrival_margin_repair_r1/integrated_failure_repair_r1/aligned_grasp_after_r7_r1/attempt_preflight_failure_summary_r1.json)，SHA256 `b9a72e0f5e9e1886108699d8ea7034ce0fca08a4d860cdde6e905210928a0a15`。

独立离线复现使用真实 `rospy` latch 派发、真实墙钟和 10 Hz SDK 合成输入：冷会话积累 20 帧约需 1.9 秒，旧入口却先读取带有小于 1 秒接收时效要求的 epoch 快照，再等待反馈窗口，快前检因此形成时间窗口不重叠。epoch 是锁存的重置事件，不是周期心跳。r7 原 fixtures 预填 20 帧、冻结 ROS 时间且模拟消息读取立即返回，未覆盖此顺序；原 18,181 项结果保持历史事实，不能据此宣称覆盖此次动态时序。第一次失败没有完整记录每次边界快照，不能将复现时间线倒填为那一次的逐调用事实。证据见[根因边界审查](/media/zhuyupei/SanStand/实验记录/Robot-Controller/ros_log/full_latest_gen41_restart_20261018T011222Z/gen58_resume_r1/observation_pose_fix/held_lattice_fix_r1/seed_wait_fix_r1/contact_feedback_fix_r1/actual_gen63_baseline_validation_20261023T041149Z/high_accuracy_grasp_r1/arrival_margin_repair_r1/integrated_failure_repair_r1/aligned_grasp_after_r7_r1/epoch_preflight_independent_review_r1/root_cause_review.json)。

修复先在原单次 5 秒观察预算内完成同一依赖的预载并等待 20 帧回调反馈，再读取原七项快照、使用当前时间执行原 guard；重试和单次读取共同受剩余预算约束。原 guard、时效阈值、发布者／epoch／选择核验和异常类型保持，未延长总期限。该入口修复只改 `tools/run_recorded_manual_grasp.py` 及其测试，在其冻结验证时另外 4,200 项 r7 来源不变；以原有 `launcher_only_revision` 绑定精确两文件差异，未重跑或改写 r7，也未据此宣称当前全范围无跳过通过。

| 验证 | 实际结果与范围 |
| --- | --- |
| 原入口红测 | 208 项：170 通过、38 失败；原 168 项全部通过，新 40 项中 38 个动态时序断言失败、2 个通过。不是 38 个实机故障。 |
| 修复后针对性验证 | 3 个独立文件、3 个 worker，247/247 通过、0 跳过，8.295846 秒；原 207 项保留，新增 40 项，无遗漏／重复／外部边界尝试。 |
| 独立真实墙钟快前检 | 冷反馈窗口从原版 5.022 秒拒绝，变为修后 1.910724 秒通过；这是离线合成传输验证，不代替在线验收。 |
| 修后原 Session.preflight 在线只读 | 2.299493 秒通过，远端健康／协议重新绑定当前实例；检查期间 manual_only=true，没有模式请求、任务启动、运动或温度查询，传输已关闭。 |

[两文件修复及独立审查](/media/zhuyupei/SanStand/实验记录/Robot-Controller/ros_log/full_latest_gen41_restart_20261018T011222Z/gen58_resume_r1/observation_pose_fix/held_lattice_fix_r1/seed_wait_fix_r1/contact_feedback_fix_r1/actual_gen63_baseline_validation_20261023T041149Z/high_accuracy_grasp_r1/arrival_margin_repair_r1/integrated_failure_repair_r1/aligned_grasp_after_r7_r1/epoch_preflight_independent_review_r1/patch_targeted_review_summary.json)通过，SHA256 `497c76a61dce7a4e54ecb2330d1845d11a2fc4e84b6e05e855cf1d2e5b59c305`；[launcher-only 版本](/media/zhuyupei/SanStand/实验记录/Robot-Controller/ros_log/full_latest_gen41_restart_20261018T011222Z/gen58_resume_r1/observation_pose_fix/held_lattice_fix_r1/seed_wait_fix_r1/contact_feedback_fix_r1/actual_gen63_baseline_validation_20261023T041149Z/high_accuracy_grasp_r1/arrival_margin_repair_r1/integrated_failure_repair_r1/aligned_grasp_after_r7_r1/epoch_window_repair_r1/launcher_revision.json) SHA256 `069262fc7a5921356eeb10c2cc49326f6a49c92bb9deae5c22e31528050bcd1c`；[修后在线只读结果](/media/zhuyupei/SanStand/实验记录/Robot-Controller/ros_log/full_latest_gen41_restart_20261018T011222Z/gen58_resume_r1/observation_pose_fix/held_lattice_fix_r1/seed_wait_fix_r1/contact_feedback_fix_r1/actual_gen63_baseline_validation_20261023T041149Z/high_accuracy_grasp_r1/arrival_margin_repair_r1/integrated_failure_repair_r1/aligned_grasp_after_r7_r1/repaired_preflight_readonly_r1/result.json) SHA256 `483f3ed6617054b92ac403c6497acd1ed30cf0ad2276723f386e62677c3eda6e`。健康响应没有发出预测请求，后续实际预测、几何、碰撞与执行仍按原规则检查。

用户指定最多 8 worker 的上限继续保留。此次只有 3 个独立测试文件，因此使用 3 个 worker；历史 r7 实际 4 worker 的结果不变。原 runner 的 `jobs <= 4` 限制本次未改，以保持严格两文件 overlay；下一次确有必要建立新的全范围冻结时，先正常修改 runner 默认值／上限并验证参数边界和 worker 隔离，再按在线相机、控制与 GUI 实测负载选择不超过 8 的并发，不能绕过限制或把本次写成已经支持 8。

第一次记录的资源只按 authorization 的 started_ns→finished_ns **10.063769342 秒入口检查／收尾窗口**关联：9 个完整采样区间覆盖 9.755102934 秒，主机平均 3.690/12 核、跟踪进程平均 2.963 核、最低可用内存 8.491 GiB、I/O wait 约 0.0697%。这些含相机、GUI 和录制背景活动；实际任务未开始，没有抓取、规划或运动性能可报告，其余闲置／录制采样不计为抓取利用率。

第二次单次授权见[用户再次确认](/media/zhuyupei/SanStand/实验记录/Robot-Controller/ros_log/full_latest_gen41_restart_20261018T011222Z/gen58_resume_r1/observation_pose_fix/held_lattice_fix_r1/seed_wait_fix_r1/contact_feedback_fix_r1/actual_gen63_baseline_validation_20261023T041149Z/high_accuracy_grasp_r1/arrival_margin_repair_r1/integrated_failure_repair_r1/aligned_grasp_after_r7_r1/request_after_entry_fix.json)，明确目标仍对准、人员已离区，最多一次、不自动重试。记录[20261025T023021.631819Z_51670fbd7f3947e8a55b06c8475440c0](/media/zhuyupei/SanStand/实验记录/Robot-Controller/grasp_records/20261025T023021.631819Z_51670fbd7f3947e8a55b06c8475440c0)已完成入口前检、1.039344 秒预热、自动 GUI ACK、generation 2 选择与真实任务启动。录制因 `observed_task_became_inactive` 自然结束，wrapper/runner 退出 6、recorder 退出 0；manifest、任务状态和 StartGrasp 响应均为同一原 failure，不能改成 unknown 或软件修复后的成功。收尾 `manual_return_verified=true`、`restored_manual`，GUI 已确认手动、任务 inactive、机械臂动作状态为已完成、手部动作列表为空。

已记录的 11 个 task_event 与 `/grasp/state` 相符：实际任务活跃 **91.430431 秒**，同 goal_id 的观察位姿控制器动作成功返回，用时 **33.304583 秒**；随后观察站合格，到最终失败 **50.832569 秒**。近场最初 `f88ed9f41ed0fd95cbe63c3c` 候选被连续碰撞检查拒绝，但后续 `4c008e23acf9cb74098d7203` 的 height-window 严格序列及两次 frozen-bundle 严格序列均已接受；最终错误是 `station_compute_wait_registration_too_late`，不能以早期候选拒绝推断物体不可抓。原始阶段及最终错误依据[独立近场证据提取](/media/zhuyupei/SanStand/实验记录/Robot-Controller/ros_log/full_latest_gen41_restart_20261018T011222Z/gen58_resume_r1/observation_pose_fix/held_lattice_fix_r1/seed_wait_fix_r1/contact_feedback_fix_r1/actual_gen63_baseline_validation_20261023T041149Z/high_accuracy_grasp_r1/arrival_margin_repair_r1/integrated_failure_repair_r1/aligned_grasp_after_r7_r1/rec2_contact_station_audit_r1/evidence_extraction.json)，修复结论另待验证。

资源只关联实际任务事件窗口：91.430431 秒中完整采样区间覆盖 **90.510871 秒**，主机平均 **4.020/12 核**，跟踪节点／子进程／本地仿真平均 **3.310 核**，最低可用内存 **8.291 GiB**，I/O wait 约 **0.880%**。观察位姿动作窗口平均主机 2.302 核；观察站合格到失败窗口平均主机 5.240 核、跟踪进程 4.433 核。选择提交到 active 的 28.341472 秒准备阶段、入口及返回手动分别列出，不把全程录制或任务结束后闲置算作抓取负载，也不把阶段墙钟全记成计算。

最终请求已有细分测量：ROS 准备 8.727828 秒，其中几何配准 7.176664 秒、桌面候选 1.475918 秒；HTTP transport 0.256469 秒，end-to-end 42.501081 秒、result age 42.935721 秒。准备 scopes 嵌套／重叠，不能简单累加，也不能用本机 `/proc` 推断远端 CPU。此处没有据平均核数或耗时宣布资源压力是失败根因或已经加速。完整[封口与阶段资源汇总](/media/zhuyupei/SanStand/实验记录/Robot-Controller/ros_log/full_latest_gen41_restart_20261018T011222Z/gen58_resume_r1/observation_pose_fix/held_lattice_fix_r1/seed_wait_fix_r1/contact_feedback_fix_r1/actual_gen63_baseline_validation_20261023T041149Z/high_accuracy_grasp_r1/arrival_margin_repair_r1/integrated_failure_repair_r1/aligned_grasp_after_r7_r1/attempt_after_entry_fix_summary_r1.json) SHA256 `260c45091334b92b53050e98585ff17769ab1fbd1d0af1e3944da7d8d3da3de9`；保留原路径、原结果和真实时间边界。

文档更正：02:33:03 的上一次 checkpoint 沿用“第二次仍运行”的状态，但当时复制的 manifest 已显示 02:32:37 封口。此为文档状态复核遗漏，现已更正；原 checkpoint、快照和回执保留原字节，详见[状态更正回执](/media/zhuyupei/SanStand/实验记录/Robot-Controller/ros_log/full_latest_gen41_restart_20261018T011222Z/gen58_resume_r1/observation_pose_fix/held_lattice_fix_r1/seed_wait_fix_r1/contact_feedback_fix_r1/actual_gen63_baseline_validation_20261023T041149Z/high_accuracy_grasp_r1/arrival_margin_repair_r1/integrated_failure_repair_r1/aligned_grasp_after_r7_r1/closed_attempt_documentation_checkpoint_r1/checkpoint_status_correction.json)。当前待办是近场登记时序的泛化修复及必要验证，最终报告待该修复完成后更新；本轮失败记录保持，尚未开始新的实机重试。

**2026-10-24 PDT 历史基线：r7 最终离线回归及手动重启验收完成**

r7 覆盖 673 个文件、18,181 个唯一用例：**18,148 通过、33 原有跳过、0 失败**，墙钟 **1,163.542 秒**，4,202 项冻结来源在运行期间不变。独立审查重建用例及阶段、出口、隔离和实际导入来源，没有遗漏、重复或外部边界尝试。相对 r6 仅两个入口及两个对应测试变化，新增 20 项、无删例，跳过集合未变；`offline_scope_complete=true`、`full_regression_passed=false` 如实保留，33 个测试体并未执行。原始 [r7 result](/media/zhuyupei/SanStand/实验记录/Robot-Controller/ros_log/full_latest_gen41_restart_20261018T011222Z/gen58_resume_r1/observation_pose_fix/held_lattice_fix_r1/seed_wait_fix_r1/contact_feedback_fix_r1/actual_gen63_baseline_validation_20261023T041149Z/high_accuracy_grasp_r1/arrival_margin_repair_r1/integrated_full_regression_r7/result.json) SHA256 为 `509fed22aa29f2a088efb236fc9031cdbbbd37906999408470ba5c58099616e5`；[独立封口](/media/zhuyupei/SanStand/实验记录/Robot-Controller/ros_log/full_latest_gen41_restart_20261018T011222Z/gen58_resume_r1/observation_pose_fix/held_lattice_fix_r1/seed_wait_fix_r1/contact_feedback_fix_r1/actual_gen63_baseline_validation_20261023T041149Z/high_accuracy_grasp_r1/arrival_margin_repair_r1/integrated_failure_repair_r1/offline_resume_astra_max_r1/r7_independent_final_review/review_closure.json)保留外部输入与子解释器审计的证据边界。

r7 基线发布依据为 [current_offline_release_r7.json](/media/zhuyupei/SanStand/实验记录/Robot-Controller/ros_log/full_latest_gen41_restart_20261018T011222Z/gen58_resume_r1/observation_pose_fix/held_lattice_fix_r1/seed_wait_fix_r1/contact_feedback_fix_r1/actual_gen63_baseline_validation_20261023T041149Z/high_accuracy_grasp_r1/arrival_margin_repair_r1/integrated_failure_repair_r1/current_offline_release_r7.json)，SHA256 `d70e5fd45f0faed5fee3786388d15399036f1723f2f4647939052b9b0c2c3070`。该发布文件证明已完成的离线范围和明确的手动重启授权，`execution_authorized=false`；新的自动抓取须另行绑定本次用户授权，不能直接沿用手动启动时的 paused 授权快照。r6 原 result／release 保留，继续作为历史验证，未改写为覆盖 r7 新增入口修复。

[手动启动](/media/zhuyupei/SanStand/实验记录/Robot-Controller/ros_log/full_latest_gen41_restart_20261018T011222Z/gen58_resume_r1/observation_pose_fix/held_lattice_fix_r1/seed_wait_fix_r1/contact_feedback_fix_r1/actual_gen63_baseline_validation_20261023T041149Z/high_accuracy_grasp_r1/arrival_margin_repair_r1/integrated_failure_repair_r1/offline_resume_astra_max_r1/manual_full_restart_r7/startup.json)及[验收结果](/media/zhuyupei/SanStand/实验记录/Robot-Controller/ros_log/full_latest_gen41_restart_20261018T011222Z/gen58_resume_r1/observation_pose_fix/held_lattice_fix_r1/seed_wait_fix_r1/contact_feedback_fix_r1/actual_gen63_baseline_validation_20261023T041149Z/high_accuracy_grasp_r1/arrival_margin_repair_r1/integrated_failure_repair_r1/offline_resume_astra_max_r1/manual_full_restart_r7/acceptance/result.json)通过；后者 SHA256 为 `164c9ff48c8be4a0e5125e6a58b027a12ee613da4d5873c217d11768ba05a546`。本次新实例的 **17 个持久节点**完成绑定，另 **1 个一次性 controller loader**正常结束；GUI 由自身确认持有 manual，20 帧 SDK 真实反馈稳定，任务与动作均 idle。本次配置的远端预测服务已与新 `/remote_grasp6d_node` 实例／启动配置绑定，并完成新的健康与协议核验。健康检查未发预测请求，不能代替下一轮实际预测、几何与执行检查；手动启动也不构成新的运动确认或实物夹持结论。

[相机实际 high_accuracy 核验](/media/zhuyupei/SanStand/实验记录/Robot-Controller/ros_log/full_latest_gen41_restart_20261018T011222Z/gen58_resume_r1/observation_pose_fix/held_lattice_fix_r1/seed_wait_fix_r1/contact_feedback_fix_r1/actual_gen63_baseline_validation_20261023T041149Z/high_accuracy_grasp_r1/arrival_margin_repair_r1/integrated_failure_repair_r1/offline_resume_astra_max_r1/manual_full_restart_r7/live_high_accuracy.json) SHA256 为 `dc4748c60bbcc0f6f0c26b1ba33859787946a4731245fbe35afd1001d0d7d88b`，来源为已验收相机进程发布的运行参数与原 baseline 核对；没有额外拍摄现场确认图像。启动／验收回执均记录未开始自动抓取、未发送运动、未查询温度和未发送关节失能。

实际 r7 仍为 **4 个并行 worker**：测试进程 CPU 合计 **4,535.96 秒**、平均 **3.898 核**；主机采样平均 **4.429/12 核**，最低可用内存 **9.716 GiB**，详见[资源汇总](/media/zhuyupei/SanStand/实验记录/Robot-Controller/ros_log/full_latest_gen41_restart_20261018T011222Z/gen58_resume_r1/observation_pose_fix/held_lattice_fix_r1/seed_wait_fix_r1/contact_feedback_fix_r1/actual_gen63_baseline_validation_20261023T041149Z/high_accuracy_grasp_r1/arrival_margin_repair_r1/integrated_failure_repair_r1/offline_resume_astra_max_r1/manual_restart_authority_repair_r1/r7_resource_summary.json)。主机采样含同期活动且晚于回归冻结开始，不能用作实际抓取负载或因果加速证明。用户后来指定后续新回归最多 **8 worker**，已写入根 `AGENTS.md`；本轮冻结运行保持 4，没有重跑已完成用例或改称 8。下一轮新回归须先完成 runner 默认值／上限及参数边界和隔离验证，再按在线控制、相机与 GUI 负载决定不超过 8 的并发。

以上为 r7 手动验收完成时的历史截点，当时 control 为 paused/revision 70、尚未切换自动。随后 active/revision 71 的同实例绑定、第一次入口拒绝、两文件修复和第二次尝试进展见文首；历史失败、unknown、软件通过和实物成功继续分开。

**2026-10-24 手动重启权限衔接修复**

现有手动启动入口错误要求持续自动抓取授权为 active，使“只恢复节点和上位机”依赖恢复自动抓取。修复后，真实重启指令、严格手动契约及原 control 的 SHA/完整快照全部保留；手动入口接受 active 或 paused，状态变化仍使旧契约失效。自动抓取入口单独严格要求 active，手动重启不能提供自动尝试授权。没有改 control 文件、抓取算法、碰撞检查或运动时限。

两入口与对应测试的旧版反例为 240 通过、12 失败；修复后同集合 252/252 通过、0 跳过，耗时 7.508 秒。冻结差异及原始失败记录在 `S/offline_resume_astra_max_r1/manual_restart_authority_repair_r1`；随后完整 r7 覆盖最终来源并通过声明范围，当前手动启动／验收已完成，结果见文首。r6 原结果及发布文件保持原字节，不宣称 r6 已覆盖此次入口改动。

手动启动前的只读前检已识别机械臂串口 `/dev/alicia_arm`→`/dev/ttyACM0` 及正确 USB 序列号，18 个配置节点中 17 个持久节点、1 个一次性 controller loader。D405 的 SDK serial_number 与既有 baseline 一致；sysfs USB serial 属于另一标识，不能据两字段数值不同误报相机变更。该前检阶段未启动相机 pipeline 或额外拍照。前检健康/协议通过只是当时依赖证据；后续手动启动验收已重新核验当前节点实例绑定，见文首回执。

**2026-10-24 历史 r6 版本与离线证据边界**

完整 r6 覆盖 673 个文件、18,161 个唯一用例：18,128 通过、33 跳过、0 失败，耗时 1,069.728 秒。集合及 setup/call/teardown 阶段由独立代理逐项重建核对；没有遗漏、重复或外部边界尝试。4,202 项来源与冻结清单一致（解析为 4,201 个路径，其中 librealsense 有一个同 SHA 别名）。相对 r5 仅两个清理工具和两个对应测试文件变化，新增 33 项，原用例未删，跳过项未增加。

33 个未执行体保持原分类：30 个历史相机元数据原路径夹具、1 个需显式启用的 SDK 软件帧测试、2 个需真实 RealSense 采集的夹具。因此 `offline_scope_complete=true`、`full_regression_passed=false` 同时保留；不能把它写成无跳过全覆盖。现存 70 个外部输入身份核对一致，独立审查另行读回当前内容 SHA；运行时 input_events 只记录元数据，当前 SHA 没有倒填为运行时内容证明。两个测试子解释器缺少最终 imports 报告，与主动终止控制流相符的证据及其局限已在独立报告保留；全部 673 个主解释器回执完整。

已通过原入口 `release_evidence` 校验的版本为 [current_offline_release_r6.json](/media/zhuyupei/SanStand/实验记录/Robot-Controller/ros_log/full_latest_gen41_restart_20261018T011222Z/gen58_resume_r1/observation_pose_fix/held_lattice_fix_r1/seed_wait_fix_r1/contact_feedback_fix_r1/actual_gen63_baseline_validation_20261023T041149Z/high_accuracy_grasp_r1/arrival_margin_repair_r1/integrated_failure_repair_r1/current_offline_release_r6.json)，SHA256 `12b9548823e0f8902178441c8e6d8374c1179372f8ebaa27928c15769928b32f`。原始 [r6 result](/media/zhuyupei/SanStand/实验记录/Robot-Controller/ros_log/full_latest_gen41_restart_20261018T011222Z/gen58_resume_r1/observation_pose_fix/held_lattice_fix_r1/seed_wait_fix_r1/contact_feedback_fix_r1/actual_gen63_baseline_validation_20261023T041149Z/high_accuracy_grasp_r1/arrival_margin_repair_r1/integrated_full_regression_r6/result.json) SHA256 为 `9f4e7835566a6ae98d470640bbd0508fa2169edeb581c09e931b14b1497b54ca`；独立审查在 `S/offline_resume_astra_max_r1/r6_independent_final_review`。在 r6 封口时，该版本尚未加载进实际节点；当前运行版本与手动启动验收以文首 r7 为准。末段补偿、接近和闭爪仍待新一轮实机验证。

本轮四个隔离 worker 的 GNU time 合计 CPU 3,816.97 秒，平均 3.568 核；覆盖约 1,052 秒的主机采样平均 4.056/12 核，最低可用内存 9.884 GiB。该采样包含同期维护，且从回归开始后才启动；不代表实际抓取负载，也不据不同代码与后台任务的两轮时长宣称因果加速。资源明细见 `S/offline_resume_astra_max_r1/r6_resource_summary.json`。

**2026-10-24 失败证据及清理校验修复**

- 被用户暂停的 r4 没有完整聚合结果，不能记作通过。其中补充观察站重配准的两项 5 秒测试等待失败；历史没有线程栈，确切原因仍未证实。保留原等待时限和生产代码，只在测试加入工作线程异常、存活状态和超时栈诊断；针对性 3/3 通过，后续 r5 四 worker 负载下同文件也为 3/3。诊断不是历史失败根因已确定的证据。
- 完整 r5 覆盖 673 个文件、18,128 项：18,094 通过、33 跳过、1 失败，耗时 1,160.739 秒；4,202 个来源文件未变、无外部边界尝试。原 `passed=false` 和 `offline_scope_complete=false` 保留。唯一失败是 `test_prune_verified_migration_sources.py` 的复制目标同大小改写检查，不是抓取运动检查。
- 清理缺陷已通过真实改写及时间戳别名反例复现：大小、inode 和时间戳相同不能证明文件内容未变。发现问题后暂停了后续原件删除，继续保全压缩资料；修复完成并通过针对性、独立及完整 r6 核验后，才放行下一批有限清单。没有改弱测试或延长等待来消除失败。
- 已审核的 71 份旧录制已完成清理，原始录制分配量合计约 55.228 GiB；这不是本次恢复以来的净增空间。回溯库仍与完成封存哈希一致。修复期间，另外 14,365 份旧失败测试文件完成全字节压缩和读回，原件当时仍保留；额外旧 r1 worker 清单当时只做只读审核。后续执行进展见本段下方。完整原录制不因保留稀疏回溯而被宣称可恢复。

两处清理修复的最终针对性验证为 53/53、37/37。迁移原件删除工具现在在持久意图后、源写租约及目标读租约持有期间，从同一 FD 重核固定 SHA；最小回溯工具将目标 SQLite 唯一 FD 的写租约延续到删除，并在前后两次校验中清理 SQLite 页面缓存、按生成时固定的 SHA/长度/元数据真实读回。时间戳别名、热缓存掩盖真实改写、最后挂载检查期间的路径替换均有旧版失败到新版通过的反例；没有通过放宽断言掩盖失败。路径检查与 unlink 之间仍不声称可对任意外部恶意 rename 实现完整原子事务。

清理执行适配器另有 10 项隔离验证，两个原生删除方法没有被覆盖。已保全的两批为 14,365 与 11,412 份完整文本/合成测试资料；原计划、原测试分类、源码备份、真实媒体、标定及当前依赖保持。T10 的 82 份保护资料与 1,062 个条件空目录只有 inode 变化、原固定内容 SHA 相同，通过精确 addendum 绑定，原因未证实；不是一般忽略 inode 的规则。最终 3,685 份实际审计（含 63 份 input_events）与 25,777 个文件、16,425 个条件目录无交叉，根代理已按原用户授权记录精确 release，后续不启动新诊断直至清理收尾。

两批实际清理均已结束并通过独立闭库读回：T10 为 14,365 个文件、10,596 个空目录；R1 为 11,412 个文件、5,829 个空目录。没有未决删除意图、多余或重复处置；这 25,777 个文件均可按原路径/SHA 从本地压缩库完整恢复。与此不同，71 份旧原始录制只保留完整非图像状态、消息定义和首尾图像样本，完整原 bag 不可恢复。原测试失败、原实机失败分类均未改变。问题索引更新保全旧字节并记录版本变更，不修改旧清理计划或封口回执。

实际来源分别见 `S/offline_resume_astra_max_r1`、`R/integrated_full_regression_r5`、`S/astra_prune_identity_repair_r1` 和外盘 `maintenance/minimal_trace_target_lease_repair_20261024_astra_r1`。r5 原失败保留；两批无损库及精确处置回执位于 `maintenance/minimal_trace_cleanup_20261024_old_failed_pytest10_r2_target_lease` 与 `maintenance/minimal_trace_cleanup_20261024_old_r1_workers_r1_target_lease`。

**2026-10-24 预抓取后的交接修复：针对性验证完成，实机待验**

此次三项属于程序实现或阶段交接错误，不是目标物不可抓的证据，也没有修改物体尺寸、可达范围、夹爪开口、碰撞余量或运动期限。

- 感知的当前帧裁剪提示保留原外层会话期限。旧规划提示到期，或同一任务正常转入末端视觉复核时，仅丢弃尚未提交的旧帧，不再发出目标丢失；丢弃帧也不推进跟踪器。真实手动、取消、目标、owner、epoch 或会话变更仍撤销。正常阶段切换另有独立回归，不能只用延长 90 秒掩盖。
- 已成功执行的预抓取在等待独立静止反馈期间保留原冻结补偿上下文。下一段复核同一方案、任务、owner、epoch、双时钟和新鲜真实反馈后接续，期限不超过原会话；dry run、失败和真实撤销不保留。正常同目标新测量不被误判为新几何撤销。旧上下文退出只清理自身，不能擦除后来创建的上下文。原笼统的 publisher unavailable 错误拆成连接、任务活跃性和 blocked 的准确原因。
- 返回手动使用原独立结束／静止边界，不再要求新录制的 4.5 GiB 余量。挂载、可写设备、归档策略、来源、实例、owner、epoch、动作结束及 GUI ACK 检查保持；新启动和新自动尝试仍要求录制空间。

| 针对性范围 | 精确结果 |
| --- | --- |
| Gateway 完整生产回调交接及相关 6 文件 | 182/182，0 跳过，28.131 秒；新增 46 项含实际录制的消息顺序、原期限、fresh feedback 和真实撤销反例。 |
| Producer 裁剪期限与正常阶段切换 | 最终新增 32/32，11.521 秒；同一最终生产修复的原相关 123/123 保持通过。不是一次 155 项全部绿的运行；中间两个测试夹具错误已单独保留。 |
| 手动返回与入口 2 文件 | 232/232，0 跳过，9.444 秒；包括 28 项新增检查。 |
| 相邻到位／未知测量 2 文件 | 54/54，0 跳过，11.237 秒。 |

上述分组不累加冒充完整回归，不证明真实末段接近或闭爪。精确来源清单为 `S/handoff_integrated_repair_r1/candidate_manifest.json`（SHA256 `32a914eda3f2c7a9b8987fdeb1f246fd4b2387898077c3cacdb4cae21f6a4a53`）；三个修复的原字节、差异、失败迭代及最终回执分别位于 `S/astra_geometry/pregrasp_compensation_handoff_repair_r1`、`S/astra_handoff/contact_crop_expiry_repair_r1`、`S/astra_runtime/manual_return_storage_fix_r1`。

**2026-10-24 修复版实机：预抓取完成，补偿交接失败**

本轮记录为 `20261024T125834.070534Z_a70f38c1f16444108f4e34c0a3ff64e5`，已封口 failure；有效任务窗口 222.189 秒。新的 17 节点、上位机、MuJoCo 3.2.3 与远端实例绑定验收通过。PENDING 在真实有界引导后转为 `CONFIRMED:MEASURED_DIRECTIONAL_RESPONSE`，没有把冷启动 PENDING 冒充已确认。

近场共 7 次严格路径 RPC，耗时 59.861 秒；局部候选仍保留真实碰撞拒绝，最终有 1 份完整方案通过。实际新闭爪仿真使用固定接触前基线与连续 actuator 控制，单指最大位移 0.0404 mm，末态双指对置有载。原始 strict lift 仍失败，现行 close-only 策略按原规则允许；这不是完整提起仿真或实物夹持成功。几何审计见 `S/astra_geometry/actual_mujoco_repaired_grasp_r1/review.md`。

近场预抓取轨迹实际提交时长 78.901 秒，完成后又取得独立静止反馈；终止消息为 `PREGRASP_COMPENSATION_FAILED: active task publisher is unavailable`。真实任务发布者连接日志没有断连证据；该错误文字同时覆盖 inactive、blocked 与失效锁存，不能按文字认定节点断开。已定位两个相互关联但须分别修复的逻辑缺口：

- 感知端只用于当前帧搜索的裁剪提示仍绑定旧近场规划截止时间。帧 source=1792846889521011829 ns、commit≈1792846889770540000 ns 跨过 phase deadline=1792846889626394510 ns，提示到期被错误升级为目标丢失；不得通过延长 90 秒或忽略真正 owner/epoch/目标撤销掩盖。
- 预抓取服务返回时清空冻结补偿上下文，任务等待静止至下一段补偿之间存在交接空档。持续 TARGET_LOST 可使该窗口中的 observation context blocked；这是强证据推断，因为历史没有记录全部 guard 操作数。最终应使用生产回调顺序复现，并保留真实撤销反例。

本轮原 `authorization.json` 的 `manual_return_verified=false` 原样保留：入口将新录制 4.5 GiB 准入门槛错误复用到手动收尾，当时可用空间约 3.78 GiB。后续独立手动专用收尾在同一节点、来源、epoch 和 20 个真实静止反馈下核实 `already_manual`、GUI-own ACK=true、任务和动作均不活跃；没有发送新的模式或运动请求。回执 `S/manual_return_low_space_r1/result.json`，SHA256 `84db0991cf1b9b79f26818918996478bb8a2f19e3b29d1884c688b0e72d2a4cf`。该后续结论不覆盖原入口收尾失败。

用户提供的 79.033 秒视频已抽帧并检查 78 秒末帧，夹爪仍张开、位于目标上方，与未执行闭爪相符。没有已验证的 ROS 时间同步，不能据手持视频量化端点偏差或认定全部瞬态无碰撞；原视频 SHA、派生帧与边界说明保存在 `S/user_motion_video_r1/review.json`。

实际任务窗口内，VMware 12 vCPU 平均使用 5.309 核，峰值 10.256 核，最低可用内存 6.804 GiB；不是资源耗尽证据。主耗时包含真实严格规划和受控实机轨迹，不能归入仿真或网络等待。精确阶段与资源报告见 `S/astra_runtime/actual_mujoco_repaired_grasp_r1/report.md`。

此前 6.1 Sol 极高只清理已审核的旧 r2 重复文本和合成测试文件，净增 1.913 GiB、到 5.115 GiB，未删任何真实录制；回溯库读回验证通过。用户现已授权扩展到较久远的已确认失败录制，仍须先逐份复核并封存最小问题证据，不删除成功／未知／标定／正在写入或当前必要数据。

新全栈停旧节点前，外部观察脚本曾错误要求惰性 MoveIt 别名集合与冷启动空集合完全相同；修正为既有严格节点 PID/父进程/cgroup 归属核验后通过，旧进程正常退出。此临时观察脚本问题未产生运动，也不能算作机械臂节点故障。原版本前检因启动来源改变而拒绝旧绑定，未发送远端 HTTP；之后新绑定健康检查通过，不能误报 WSL 离线。

**2026-10-24 真实入口修复与本轮实机停止点**

先前统一入口新增了确认前置条件，却没有覆盖任务端已有的 PENDING 观察引导路径；另将启动文件的 flat ROS 参数误当作父字典读取。两项均属于本次实现／衔接错误，不能归因于物体或 WSL。原测试用了虚构嵌套结构，这是验证输入覆盖错误。

入口现按已有合同接入允许的 PENDING 观察引导，保留所有动作端实际确认规则；参数树根据真实 909 个启动 leaf 重建并严格核对类型／冲突。预热调整至慢前检之后，保留原 30 秒时限；精确核验的入口版本见 [launcher revision r3](/media/zhuyupei/SanStand/实验记录/Robot-Controller/ros_log/full_latest_gen41_restart_20261018T011222Z/gen58_resume_r1/observation_pose_fix/held_lattice_fix_r1/seed_wait_fix_r1/contact_feedback_fix_r1/actual_gen63_baseline_validation_20261023T041149Z/high_accuracy_grasp_r1/arrival_margin_repair_r1/integrated_failure_repair_r1/launcher_revision_r3/revision.json)。相关范围先 303／303，再按修改覆盖 172／172、最终入口 158／158；集合有交集，不能累加，更不能宣称旧 17,836 通过已覆盖新入口。最终真实 [只读前检](/media/zhuyupei/SanStand/实验记录/Robot-Controller/ros_log/full_latest_gen41_restart_20261018T011222Z/gen58_resume_r1/observation_pose_fix/held_lattice_fix_r1/seed_wait_fix_r1/contact_feedback_fix_r1/actual_gen63_baseline_validation_20261023T041149Z/high_accuracy_grasp_r1/arrival_margin_repair_r1/integrated_failure_repair_r1/live_readonly_preflight_r2/result.json)通过；该前检未切自动或发送运动。

第一份 [20261024T105154 前检记录](/media/zhuyupei/SanStand/实验记录/Robot-Controller/grasp_records/20261024T105154.474823Z_c799f54a24f74d14a83e0b06f5ca550d/result_summary.json)因旧参数接口 KeyError 中断，没有进入抓取；录制封口结果保留 interrupted，不写成实物抓取失败。后续 [20261024T105955 实机记录](/media/zhuyupei/SanStand/实验记录/Robot-Controller/grasp_records/20261024T105955.362283Z_09876da49725454083e879d6a0aad109/result_summary.json)结果为 failure，[执行授权与收尾](/media/zhuyupei/SanStand/实验记录/Robot-Controller/grasp_records/20261024T105955.362283Z_09876da49725454083e879d6a0aad109/authorization.json)明确 manual_return_verified=true，wrapper 返回 6、bag 已封口。

| 实际阶段 | 证据与结论 |
| --- | --- |
| 入口与控制确认 | 本轮实际起始为 CONFIRMED；不能以此冒充 PENDING 引导已完成实机验证。预热交接前尚余 24.615 秒。 |
| 补充观察 | 审计方案进入执行，主运动 30.561 秒成功，位置残差约 11.2 mm、姿态 1.88°；随后 measurement_requalified 与新的测量回执通过。 |
| 近场候选 | 三个候选分别通过严格路径检查，MuJoCo raw response 均 IK／collision 为 true、contact 为 false。错误包装曾把它们统记 MOVEIT_CHECK_ERROR，不能据此说不可达。 |
| 最终停止 | 原近场 90 秒，候选截止扣除既有 2 秒发布余量；第四次路径检查遭剩余预算拒绝，最终 NEAR_FIELD_DIRECT_TIMEOUT。观测站 invalidated 是停止后的事件，不是首要失败原因。 |
| 实物结果 | 未下发接触／闭爪；用户照片反映补充观察到位后的状态，不能把仿真推测写成实物碰撞或物体不可抓。 |

[三份原始 HTTP 输入及来源](/media/zhuyupei/SanStand/实验记录/Robot-Controller/ros_log/full_latest_gen41_restart_20261018T011222Z/gen58_resume_r1/observation_pose_fix/held_lattice_fix_r1/seed_wait_fix_r1/contact_feedback_fix_r1/actual_gen63_baseline_validation_20261023T041149Z/high_accuracy_grasp_r1/arrival_margin_repair_r1/integrated_failure_repair_r1/astra_geometry/actual_nearfield_sim_r1/frozen/pins.json)、[原版冻结重放](/media/zhuyupei/SanStand/实验记录/Robot-Controller/ros_log/full_latest_gen41_restart_20261018T011222Z/gen58_resume_r1/observation_pose_fix/held_lattice_fix_r1/seed_wait_fix_r1/contact_feedback_fix_r1/actual_gen63_baseline_validation_20261023T041149Z/high_accuracy_grasp_r1/arrival_margin_repair_r1/integrated_failure_repair_r1/astra_geometry/actual_nearfield_sim_r1/replay_result.json)与[因果量化](/media/zhuyupei/SanStand/实验记录/Robot-Controller/ros_log/full_latest_gen41_restart_20261018T011222Z/gen58_resume_r1/observation_pose_fix/held_lattice_fix_r1/seed_wait_fix_r1/contact_feedback_fix_r1/actual_gen63_baseline_validation_20261023T041149Z/high_accuracy_grasp_r1/arrival_margin_repair_r1/integrated_failure_repair_r1/astra_geometry/actual_nearfield_sim_r1/causal_metrics.json)表明：重放响应与现场全字段相同；在首次指接触前，模拟物体已分别位移 2.720／2.657／2.437 mm。首次单指接触时被用于拒绝的总位移主要为法向沉降（2.751／2.711／2.556 mm），切向仅 0.227／0.222／0.205 mm。原 2.0 mm 判据从场景初始位置计量，因此把先发生的重力／支撑软接触运动误称为单指致不稳定；同一计算还混用了积分前派生位置和积分后状态。此项现已归类为仿真实现与时序归因缺陷，修复验证进行中。

注册后的物体与当前实测支撑面之间初始约有 1.726 mm 间隙。代码明确采用注册物体＋当前支撑平面的场景估计，不能把它误称为 HTTP 变换丢失；其物理一致性需要沉降诊断，本轮不擅改支撑面。另原闭爪循环每 2 ms 直接改双指 qpos 约 0.714 mm／指并清零速度，与后续持续伺服阶段不一致；一并核对并修正。禁止通过扩大 2 mm 位移界、4 mm 支撑穿透界、缩物体或要求用户重新摆放使该回放通过。

**2026-10-24 闭爪动力学修复：完整 r3 离线范围已完成**

当前根因属于仿真实现／时序归因错误。原闭爪方法与 2026-09-23 的历史实现 AST 相同，属于此次真实输入暴露的既有缺陷；这不证明历次场景或输入始终相同。三条真实候选已经通过预抓取、接近和抓取路径检查，不能用后续仿真拒绝或外层 MOVEIT_CHECK_ERROR 包装反推物体不可达／开口不足，也不要求用户重新摆放目标物。

修复以有界自然支撑准备后的单一位置为闭爪基准，准备期间继续拒绝禁碰、手指提前干预和无承载支撑；保留自由物体速度，不归零或移动物体制造静止。闭爪仅发送实际伺服 ctrl，关闭与预载共用原请求的一次预算，每步同步积分后的接触与位置。原 2 mm 单指位移界、4 mm 支撑穿透界、CAD／开口映射、质量与摩擦界均不变。MuJoCo 的 BADQPOS／BADQVEL／BADQACC 自动重置被明确拒绝，避免异常重置伪造有效末态。客户端保留原闭爪失败原因，不再把尚未运行的升举证据缺失追加成第二个根因。

[正式生产原输入重放](/media/zhuyupei/SanStand/实验记录/Robot-Controller/ros_log/full_latest_gen41_restart_20261018T011222Z/gen58_resume_r1/observation_pose_fix/held_lattice_fix_r1/seed_wait_fix_r1/contact_feedback_fix_r1/actual_gen63_baseline_validation_20261023T041149Z/high_accuracy_grasp_r1/arrival_margin_repair_r1/integrated_failure_repair_r1/astra_geometry/actual_nearfield_sim_r1/production_repaired_replay_result.json)绑定 server `47b5cccd1ee6620f2bee1aad6137e49d601998eb3b1742bab7c3ac67cc8dc24d`：三份原 HTTP 输入都形成承载双指闭合，现有 close-hold-only 策略通过；原始 simulation_ok、lift_success 仍为 false，严格升举策略继续拒绝。不能把闭爪修复写成完整仿真或实物夹持成功。[完整修复证据与保留限制](/media/zhuyupei/SanStand/实验记录/Robot-Controller/ros_log/full_latest_gen41_restart_20261018T011222Z/gen58_resume_r1/observation_pose_fix/held_lattice_fix_r1/seed_wait_fix_r1/contact_feedback_fix_r1/actual_gen63_baseline_validation_20261023T041149Z/high_accuracy_grasp_r1/arrival_margin_repair_r1/integrated_failure_repair_r1/astra_geometry/actual_nearfield_sim_r1/final_server_closure_report.md)。

| 验证范围 | 实际结果 |
| --- | --- |
| 本机原生动力学及服务协议 | 162／162，0 跳过，18.597 s；包含尺寸／姿态变化、真实单指推移、无支撑、初始干涉、非有限输入、自动重置和三份真实 payload。 |
| 相关 17 文件 | 1,446／1,446，0 跳过，77.685 s；与完整回归有交集，不累加。 |
| 当前完整声明范围 r3 | 671 文件、18,023 用例：17,990 通过、33 既有条件跳过、0 失败；1,697.782 s。4,199 个来源文件无变化，0 越界、0 重复／遗漏、0 坏文件。 |

[完整 r3 原结果](/media/zhuyupei/SanStand/实验记录/Robot-Controller/ros_log/full_latest_gen41_restart_20261018T011222Z/gen58_resume_r1/observation_pose_fix/held_lattice_fix_r1/seed_wait_fix_r1/contact_feedback_fix_r1/actual_gen63_baseline_validation_20261023T041149Z/high_accuracy_grasp_r1/arrival_margin_repair_r1/integrated_full_regression_r3/result.json)保持 `offline_scope_complete=true`、`full_regression_passed=false`，明确 33 个测试体未执行。[独立最终复核](/media/zhuyupei/SanStand/实验记录/Robot-Controller/ros_log/full_latest_gen41_restart_20261018T011222Z/gen58_resume_r1/observation_pose_fix/held_lattice_fix_r1/seed_wait_fix_r1/contact_feedback_fix_r1/actual_gen63_baseline_validation_20261023T041149Z/high_accuracy_grasp_r1/arrival_margin_repair_r1/integrated_failure_repair_r1/astra_handoff/server_review_r1/final_review.md)没有新增阻断：原 90 秒仅约束选择及首次提交，已接收的正常执行改用原外层会话期限，预抓取后的 20 秒视觉复核及 12 秒确认仍启用。本次没有再加交接层、延长原超时或放宽碰撞检查。

[新版本清单](/media/zhuyupei/SanStand/实验记录/Robot-Controller/ros_log/full_latest_gen41_restart_20261018T011222Z/gen58_resume_r1/observation_pose_fix/held_lattice_fix_r1/seed_wait_fix_r1/contact_feedback_fix_r1/actual_gen63_baseline_validation_20261023T041149Z/high_accuracy_grasp_r1/arrival_margin_repair_r1/integrated_failure_repair_r1/current_offline_release_r3.json)绑定全部源码、实际测试、物理模型和 pin 链，仅表示磁盘上的安装版本已验证；运行实例仍待用现有 full_stack_start 完整加载验收，不能把旧进程视为新版本。

[本轮资源记录](/media/zhuyupei/SanStand/实验记录/Robot-Controller/ros_log/full_latest_gen41_restart_20261018T011222Z/gen58_resume_r1/observation_pose_fix/held_lattice_fix_r1/seed_wait_fix_r1/contact_feedback_fix_r1/actual_gen63_baseline_validation_20261023T041149Z/high_accuracy_grasp_r1/arrival_margin_repair_r1/integrated_failure_repair_r1/full_r3_resource_summary.json)：4 路回归累计 CPU 7,089.40 秒，完整运行平均 4.176 核。VMware 提供 12 vCPU，20 个实际采样点跨度 27.916 秒，整机采样均值约 9.184 核、回归进程约 4.574 核，最低可用内存 7.072 GiB、IO wait 0.215%；这是回归和原有在线节点并存时的样本，不能外推为整轮总机均值或实机抓取提速。此次完整回归较 r2 的 1,349.509 秒更长，没有声称加速。自动实机尝试前离线回归进程已经退出。


**原冻结版本的完整离线范围与启动验收**

[完整 r2 结果](/media/zhuyupei/SanStand/实验记录/Robot-Controller/ros_log/full_latest_gen41_restart_20261018T011222Z/gen58_resume_r1/observation_pose_fix/held_lattice_fix_r1/seed_wait_fix_r1/contact_feedback_fix_r1/actual_gen63_baseline_validation_20261023T041149Z/high_accuracy_grasp_r1/arrival_margin_repair_r1/integrated_full_regression_r2/result.json)：670 个测试文件、4 个独立隔离 worker，冻结 4,196 个来源。共收集 17,869 个用例，17,836 通过、33 跳过、0 失败、0 收集错误；精确用例无重复或遗漏，来源未变，离线边界访问为 0。耗时 1,349.509 秒（22 分 29.5 秒）。跳过仍为 30 项旧相机元数据、2 项真实 RealSense 采集和 1 项须显式启用的 SDK 软件帧测试；未把跳过写成执行通过，因此 full_regression_passed=false。

[原冻结发布记录](/media/zhuyupei/SanStand/实验记录/Robot-Controller/ros_log/full_latest_gen41_restart_20261018T011222Z/gen58_resume_r1/observation_pose_fix/held_lattice_fix_r1/seed_wait_fix_r1/contact_feedback_fix_r1/actual_gen63_baseline_validation_20261023T041149Z/high_accuracy_grasp_r1/arrival_margin_repair_r1/integrated_failure_repair_r1/current_offline_release.json)绑定上述原始结果及 4,196 来源；本次后来发现的尝试入口修改已作为独立、精确的 launcher-only revision 保存，不能冒充这个完整 r2 已覆盖的代码。

[实测资源](/media/zhuyupei/SanStand/实验记录/Robot-Controller/ros_log/full_latest_gen41_restart_20261018T011222Z/gen58_resume_r1/observation_pose_fix/held_lattice_fix_r1/seed_wait_fix_r1/contact_feedback_fix_r1/actual_gen63_baseline_validation_20261023T041149Z/high_accuracy_grasp_r1/arrival_margin_repair_r1/integrated_failure_repair_r1/full_r2_resource_summary.json)：在隔离容器内测得 pytest 累计 CPU 6,106.02 秒，平均约 4.525 个核；采样到各进程 RSS 总和峰值 1.243 GiB（共享页可能重复计算）。资源采样未覆盖最初约 37 秒，峰值只代表观察区间。这是离线验证实测，不能称为真实抓取提速。

[全节点与上位机手动验收](/media/zhuyupei/SanStand/实验记录/Robot-Controller/ros_log/full_latest_gen41_restart_20261018T011222Z/gen58_resume_r1/observation_pose_fix/held_lattice_fix_r1/seed_wait_fix_r1/contact_feedback_fix_r1/actual_gen63_baseline_validation_20261023T041149Z/high_accuracy_grasp_r1/arrival_margin_repair_r1/integrated_failure_repair_r1/manual_full_stack_r1/acceptance/result.json)通过：17 个持久节点、两个 controller、当前相机同步 RGB-D、GUI 手动 ACK、20 帧静止 SDK 反馈、实际进程和源码缓存环境绑定、当前远端预测依赖均核验。此次启动没有开始抓取、查询温度或下发关节失能。手动验收允许尚待实际运动确认的 PENDING，不能代替自动动作授权。

[本轮新用户授权](/media/zhuyupei/SanStand/实验记录/Robot-Controller/ros_log/full_latest_gen41_restart_20261018T011222Z/gen58_resume_r1/observation_pose_fix/held_lattice_fix_r1/seed_wait_fix_r1/contact_feedback_fix_r1/actual_gen63_baseline_validation_20261023T041149Z/high_accuracy_grasp_r1/arrival_margin_repair_r1/integrated_failure_repair_r1/user_alignment_and_grasp_20261024_r1.json)原文：wsl端已经启动了，已经对准了目标物，可以执行抓取任务。[新鲜只读前检](/media/zhuyupei/SanStand/实验记录/Robot-Controller/ros_log/full_latest_gen41_restart_20261018T011222Z/gen58_resume_r1/observation_pose_fix/held_lattice_fix_r1/seed_wait_fix_r1/contact_feedback_fix_r1/actual_gen63_baseline_validation_20261023T041149Z/high_accuracy_grasp_r1/arrival_margin_repair_r1/integrated_failure_repair_r1/fresh_alignment_precheck_r1/result.json)确认使用 high_accuracy，GUI 手动、任务 IDLE、feedback_ready=true，但执行确认仍为 PENDING:POSITIVE_ENABLE_REQUESTED、motion_enabled=false。该状态不是物体不能抓、视角失败或碰撞拒绝；属于冷启动路径与尝试入口衔接不完整。

[冷启动入口审计](/media/zhuyupei/SanStand/实验记录/Robot-Controller/ros_log/full_latest_gen41_restart_20261018T011222Z/gen58_resume_r1/observation_pose_fix/held_lattice_fix_r1/seed_wait_fix_r1/contact_feedback_fix_r1/actual_gen63_baseline_validation_20261023T041149Z/high_accuracy_grasp_r1/arrival_margin_repair_r1/integrated_failure_repair_r1/astra_runtime/cold_start_pending_handoff_readonly_r1/audit.json)指出：已有任务端允许精确 PENDING 状态进入绑定已审计远场观察轨迹的 bootstrap，通过实际小步反馈建立确认；新尝试入口却复用了要求事先 CONFIRMED 的旧空闲门，令该合法路径不可达。修复范围限定启动尝试入口及其测试，不放行 UNCONFIRMED、不伪造 motion_enabled、不改真实反馈阈值或碰撞检查。此次问题未在完整 r2 测试中被覆盖，是本轮验证覆盖缺口，保留事实，不把原回归通过描述成所有启动状态已验证。

**本轮落实的生产修复**

- 观测站交接：首次新增相机 `stationary_temporal` 参数时更新已存在的父项，使早期 ROS 参数缓存订阅者获得完整配置；后续保持叶项更新。真实 ROS 缓存反例与 r11 原始消息证明摘要失配原因，原摘要、来源与有效期规则保持。
- 张爪参考交接：有限非闭合张爪可以接收已有 SDK handoff，绑定原 epoch、手臂 words、开口和时效；手臂保持提交及最终夹爪发布在同一参考锁内复核，ACK 等待在锁外。失效或切手动继续拒绝。
- 失败归还手动：将已停止并静止的任务归还 GUI 与自动运动就绪分开，仍验证 20 份新鲜静止反馈、owner、epoch、无活动任务以及 GUI 回执；保留 UNCONFIRMED，不凭手动恢复生成自动执行授权。
- 审计路径：保留完整审计文件路径，修复长 SanStand 目录被截断后无法核验的问题；保留审计内容和 SHA 校验。
- 本次启动和尝试入口绑定当前源码、实际节点进程与当前服务地址，支持手动启动后等用户对准；每次自动尝试前重新核验远端预测服务，不复用旧 PID 或旧健康回执。

之前同一修复工作中的视角、关节修正余量、到位误差范围和侧移提案改动，本轮按最终代码共同回归；下文保留各自历史与离线证明范围。未缩小目标或碰撞余量，未放宽原关节／连续路径／执行确认门；`high_accuracy` 使用、`saved_baseline` 保留不用，温度查询与软件温度反应保持关闭。

**已封口的定向验证；有交集，不能累加**

| 验证 | 结果 | 范围 |
| --- | --- | --- |
| 52 文件统一复测 | 1,661 / 1,665，4 失败，0 跳过；115.852 s | 首轮 33 个非零文件中的 31 个已全部通过，2 个独立旧范围明确排除；剩余 4 个来自刚恢复的 GEN24 旧分支预期 |
| GEN24 最终整个文件 | 23 / 23，0 跳过；9.466 s | 原始数据当前完整归属交集正例；显式受控 partial RGB 进入对角恢复；4 个缺证据负例实际触发并拒绝 |
| 本机原生 MuJoCo 两文件 | 142 / 142，0 跳过；11.623 s | 使用启动所用 MuJoCo 3.2.3，原 3 条跳过的模型编译／逆解／执行器力参考实际执行 |
| GEN6 原始消息回放 | 22 / 22，0 跳过；4.696 s | 属于 52 文件复测；读取校验后的原归档 ROS wire，未制造录制 |
| 冷进程夹爪／标定兼容 | 76 / 76，0 跳过；13.561 s | 真实 ROS 生成服务类型与 OpenCV 4.2 格式兼容；生产代码未改 |

完整 r1 的原始失败、完整 r2 的最终结果必须分别保存。首轮发现的失败包括真实路径截断缺陷、测试依赖替身过期、历史算法预期过时、隔离运行环境与来源冻结问题，并非一种原因。所有测试预期修改需有对应当前／历史证据；不通过修改断言放行实际缺证据路径。

**历史输入的恢复及未覆盖部分**

从本地压缩回溯库恢复 4 个小型文件，共 3,305,421 B；原路径和 SHA 均核验。GEN6 完整 bag 仍不可恢复，但原保存的 64 条序列化消息包含测试所需 6 个输入；测试保留原 bag 优先，缺失时严格验证原归档消息。GEN24 两个文本输入恢复后，三份原 NPZ 完整，揭示的是 GEN57 后分割路径变化，不是原始输入损坏。

仍缺的历史相机元数据与真实 RealSense 采集，以及须明确启用硬件 SDK 的用例，按实际跳过保留；不编造输入。当前 MuJoCo 的三项原跳过已解决。独立外围模型路径检查仍为 11/12，未用的 Bessica 模型大小写问题保留，不称全仓库所有检查无故障。

**后续执行约束**

用户询问可否临时关闭 WSL；离线回归不依赖它。当前启动实际依赖 WSL 的是 GraspNet / 6D 预测服务，MuJoCo 使用本机 127.0.0.1:8002。启动前读取实际配置、核验当前服务及协议，启动后绑定本次节点进程；未就绪时保持停止，不进入自动。先前未从关闭询问推定 WSL 状态；用户随后已明确已启动，本轮前检仍须重新核验服务。

下列审计片段保存 17 条原记录的分类与原因证据；其中“待完整验证”的文字对应片段封稿时刻，最终统一回归与启动状态由本报告文首的封口回执更新。

**可合并报告片段：原始失败分类、几何修复及验证边界**

封稿时间：2026-10-24T03:22:49.792954+00:00。本片段汇总既有 17 条记录、此前授权完成的几何回放和最新三个测试文件修复；本次封稿只读项目并写 SanStand，没有修改工作树或再次运行测试。全部证据链接为绝对文件路径，移入项目 docs 后仍可解析。

已证实多类程序交接／实现缺陷，以及有限视角和候选搜索的不足；没有证据把本轮失败归为物体物理上不可抓。r10 的新构造链是 **3 组改善、1 组严格拒绝**；r11 是缓存与交接的离线修复，均未获得修复后的补观实物夹持成功。完整 r1 仍为 **17,771 collected／17,530 passed／178 failed／63 skipped**，最新三文件小组为 **12/12 通过**；两种结果必须分别保留。修复后完整统一回归及本轮节点／GUI 验收由主报告另行填入，本文不预先宣告成功。

核对原窗口为 PDT 2026-10-22 18:00:37 至 2026-10-23 18:00:37。17 份原记录逐份保留：16 failure、1 unknown，均已封口；本次重新读回核对 17 份 result_summary.json 的 SHA256 均与原清单一致。unknown 有另外的用户夹持确认，未提起。编号 r2 排除验收但保留故障；r4 实际直接接触，不能算一次完整补观。现有目标物按用户说明均可抓；本次没有任何一项证据证明目标物在物理上不可抓。

同一轮可以同时归入多层：交接逻辑指 owner／阶段／身份／参考生命周期；实现缺陷指具体错误分支或竞态；选位／候选算法限制指有限搜索与设计约束不充分；真实反馈异常指记录中真实响应未达合同；几何保守拒绝指当前模型与路径未获分离证明。这些不是可相互替代的结论。程序拒绝既可能正确守住边界，也可能暴露上游方案不佳；不能由拒绝次数推导物体不可抓。

统一证据根：`E=/media/zhuyupei/SanStand/实验记录/Robot-Controller`；`R=/media/zhuyupei/SanStand/实验记录/Robot-Controller/ros_log/full_latest_gen41_restart_20261018T011222Z/gen58_resume_r1/observation_pose_fix/held_lattice_fix_r1/seed_wait_fix_r1/contact_feedback_fix_r1/actual_gen63_baseline_validation_20261023T041149Z/high_accuracy_grasp_r1/arrival_margin_repair_r1`；`S=R/integrated_failure_repair_r1`。原结果链接包含完整 record_id；原授权、命令结果、bag 封口、SHA256 和轮次映射见 [17 份原记录清单](/media/zhuyupei/SanStand/实验记录/Robot-Controller/ros_log/full_latest_gen41_restart_20261018T011222Z/gen58_resume_r1/observation_pose_fix/held_lattice_fix_r1/seed_wait_fix_r1/contact_feedback_fix_r1/actual_gen63_baseline_validation_20261023T041149Z/high_accuracy_grasp_r1/arrival_margin_repair_r1/review_24h_20261024T010037Z/evidence_inventory.json)。历史时间线来自[原 24 h 复盘](/home/zhuyupei/alicia_wa_full/.worktrees/protocol-v3-upgrade/docs/verification/2026-10-23-supplemental-grasp-24h-review.md)。该复盘中“r1／r11 尚未修复”的文字是旧时间截面，本文只用后续明确证据更新其软件状态，不改写历史结果。

| 序号／PDT 开始时间／轮次 | 原记录 | 类型 | 已证实事实／停止点 | 修复证据与当前边界 |
| --- | --- | --- | --- | --- |
| 1／10-22 21:36:16／早期补观 | [20261023T043616.324437Z_b686a287a42e46d9b953c5c51cd3056d](/media/zhuyupei/SanStand/实验记录/Robot-Controller/grasp_records/20261023T043616.324437Z_b686a287a42e46d9b953c5c51cd3056d/result_summary.json)<br>机器 `failure` | 交接逻辑／身份判定；根因尚未唯一证实 | `OBSERVE_RETURN_TARGET_CHANGED`；观察运动 26.954 s 完成、观测站曾通过。最后好／首坏帧目标区域深度有效率 94.978%／95.236%；70 测量点、18 可信点属于额外小连通域。 | 保留原 failure。不能断言整物体缺测、物体移动或归因某一新视角算法；本轮没有该原案完整修复闭环。 |
| 2／10-22 23:11:21／前置配置 1 | [20261023T061121.597011Z_80780356a61043f39df0025c6bb1c39e](/media/zhuyupei/SanStand/实验记录/Robot-Controller/grasp_records/20261023T061121.597011Z_80780356a61043f39df0025c6bb1c39e/result_summary.json)<br>机器 `failure` | 感知配置／支撑证据失效；具体机制未完全闭环 | `initial_station_current_support_invalidated`（generation 5）；未进入抓取。 | 恢复 high_accuracy 后出现 13.410 s 无运动初始方案和连续目标测量，是局部改善；不证明本案的全部因果链或完整抓取。 |
| 3／10-22 23:26:34／前置配置 2 | [20261023T062634.658776Z_96646f85f9844a59b1d12e3f11722597](/media/zhuyupei/SanStand/实验记录/Robot-Controller/grasp_records/20261023T062634.658776Z_96646f85f9844a59b1d12e3f11722597/result_summary.json)<br>机器 `failure` | 感知配置／支撑证据失效；具体机制未完全闭环 | 同一拒绝（generation 6）；未进入抓取。 | 与上一份分开保留。saved_baseline 保留不用；本次没有重新对该配置作实机 A/B 证明。 |
| 4／10-22 23:53:22／前置单视角 1 | [20261023T065322.126286Z_e397ad4e157c4660aafe9c1f3565f6e8](/media/zhuyupei/SanStand/实验记录/Robot-Controller/grasp_records/20261023T065322.126286Z_e397ad4e157c4660aafe9c1f3565f6e8/result_summary.json)<br>机器 `failure` | 交接逻辑＋实现缺陷 | 已发布接触方案在手动→自动交接报 `CONTACT_PREGRASP_PUBLISHED_PLAN_REQUIRED`；未获执行授权。 | 已修空闲事实交接，下一轮实际进入预抓取；r4 又证明首次修复遗漏空闲 epoch 条件。不能称最初修复覆盖所有消息顺序。 |
| 5／10-23 00:16:38／前置单视角 2 | [20261023T071638.014678Z_91093379d8ba4cd0826781e062d4a0ea](/media/zhuyupei/SanStand/实验记录/Robot-Controller/grasp_records/20261023T071638.014678Z_91093379d8ba4cd0826781e062d4a0ea/result_summary.json)<br>机器 `failure` | 真实到位偏差＋端点／保持轴可达性不足 | 预抓取实际位置误差 15.329 mm；32-count 保持轴导引预测仍 13.625 mm，`PREGRASP_HELD_AXES_GUIDE_DOES_NOT_REACH_FIXED_GOAL`。 | 改善预抓取落点余量后，下一轮得到用户确认夹持。原补偿拒绝有效；不同现场轮次不能当严格 A/B，也不证明当前版本单视角已重新验收。 |
| 6／10-23 00:44:49／单视角人工确认夹持 | [20261023T074449.086699Z_76a9b1fd73e04ff1aee91e96d5c66294](/media/zhuyupei/SanStand/实验记录/Robot-Controller/grasp_records/20261023T074449.086699Z_76a9b1fd73e04ff1aee91e96d5c66294/result_summary.json)<br>机器 `unknown` | 结果证据边界；不列作已证实抓取失败 | 机器 `unknown`／`GRASP_HOLD_UNVERIFIED`，闭爪接受且未提起；用户随后文字和照片确认夹住。 | 同时保留机器 unknown 和独立人工确认。仅对应当时单视角版本，不替代补充视角、提起或当前版本验收。 |
| 7／10-23 00:51:26／r1 | [20261023T075126.189079Z_76beb6a60d804e0297a94d952a873990](/media/zhuyupei/SanStand/实验记录/Robot-Controller/grasp_records/20261023T075126.189079Z_76beb6a60d804e0297a94d952a873990/result_summary.json)<br>机器 `failure` | 交接逻辑缺口＋新增发现的实现竞态 | 自动张爪 `CONTROLLER_REFERENCE_INVALID`，arm goal 为 0。原窗口 9 份成功参考均为 `sdk_handoff_required`，开口 28.8 mm、SDK 手臂参考未变。 | 现增加有限张爪 handoff 并绑定 epoch／SDK words／原开口；发布前及最终夹爪提交原子复核。独立竞态反例已复现并修复，262 项离线通过；没有自动张爪现场成功记录。竞态不是已证明在历史 r1 发生的事实。 |
| 8／10-23 00:54:43／r2，用户排除验收 | [20261023T075443.154296Z_82636a514182429dae3e4b59a20e2ae9](/media/zhuyupei/SanStand/实验记录/Robot-Controller/grasp_records/20261023T075443.154296Z_82636a514182429dae3e4b59a20e2ae9/result_summary.json)<br>机器 `failure` | 真实反馈异常后的有效中止；另有手动收尾逻辑错误 | 主观察已运动；反馈不连续恢复后仍 `OBSERVE_RETURN_ACTUATION_UNCONFIRMED`。原自动收尾 `AssertionError`，未立即恢复手动。 | 分两层：执行未确认时停止后续动作应保留，底层反馈不连续未证明修复；收尾把自动运动就绪误作归还 GUI 的条件已拆开，34 项离线通过。新 validator 保留未确认状态，仍要求结束／静止／owner／epoch／新鲜反馈与 GUI ACK；不授权运动。后续手动／新 epoch 恢复不能抹去原故障。 |
| 9／10-23 01:00:14／r3 | [20261023T080014.824313Z_3e10cdc5160c4c0f879b83412aa4f27c](/media/zhuyupei/SanStand/实验记录/Robot-Controller/grasp_records/20261023T080014.824313Z_3e10cdc5160c4c0f879b83412aa4f27c/result_summary.json)<br>机器 `failure` | 选位／有限候选算法限制＋几何保守拒绝 | 32 桌面候选全部扫掠拒绝，7 模型候选缺证据或可执行阶段；真实 CAD 端点复核仍 0/32 可证明分离。原侧面信息增量约 3.2 mm。 | 改用同方向已验收端点作强视角搜索起点，冻结输入预测 6.125 mm。只证明搜索改善；共同接触带、完整可行抓取均未由此证实。32 全拒绝不等于物体不可抓。 |
| 10／10-23 05:33:56／r4，实际直接接触 | [20261023T123356.124363Z_494636d882e3458784e9c029229d60d7](/media/zhuyupei/SanStand/实验记录/Robot-Controller/grasp_records/20261023T123356.124363Z_494636d882e3458784e9c029229d60d7/result_summary.json)<br>机器 `failure` | 交接逻辑＋实现遗漏 | 选中直接接触计划，`CONTACT_PREGRASP_PUBLISHED_PLAN_REQUIRED`，arm goal 为 0；未执行补观。 | 已定位空闲 SDK epoch 更新清掉 inactive 事实，补充该事件分支。不能列为补观搜索／补观执行成功；仍需与当前整链联合验收。 |
| 11／10-23 05:39:55／r5 | [20261023T123955.691118Z_0e0904a3b1cd4ec69c64b5c7ce4f5d62](/media/zhuyupei/SanStand/实验记录/Robot-Controller/grasp_records/20261023T123955.691118Z_0e0904a3b1cd4ec69c64b5c7ce4f5d62/result_summary.json)<br>机器 `failure` | 阶段交接逻辑＋实现误分类 | 补观到位和测量通过，首帧尚未本地登记时 `TARGET_PROCESSING_PENDING` 被当成接触计划，`NEAR_FIELD_PLAN_PHASE_INVALID`。 | 等待提示分类已修；r6 实际越过该分支进入候选评估。此局部分支有后续实机证据，不能扩大成整个观测站生命周期已验证。 |
| 12／10-23 05:57:57／r6 | [20261023T125757.519152Z_2e8b01f5ecf34212b1f217ef5e5fc795](/media/zhuyupei/SanStand/实验记录/Robot-Controller/grasp_records/20261023T125757.519152Z_2e8b01f5ecf34212b1f217ef5e5fc795/result_summary.json)<br>机器 `failure` | 选位／候选算法限制＋几何保守拒绝 | 32 桌面候选再次全部扫掠拒绝，2 模型候选也被几何拒绝；预测信息增量约 3.354 mm，未预测共同接触带。 | 修正较强目标不可达时丢弃中间可行视角的搜索问题，改为约束内最大化侧面信息。r3 的搜索修复未解决此场景；不删碰撞检查、不缩目标、不宣称物体不能抓。 |
| 13／10-23 06:14:23／r7 | [20261023T131423.485386Z_e5e8455bebab4c2cbf44e07c34f5bce4](/media/zhuyupei/SanStand/实验记录/Robot-Controller/grasp_records/20261023T131423.485386Z_e5e8455bebab4c2cbf44e07c34f5bce4/result_summary.json)<br>机器 `failure` | 选位算法设计遗漏＋有效限位拒绝 | 较强视角增量约 5.343 mm；主运动成功，实测 16.940 mm 偏差；补偿 `CONTACT_LINEAR_COMPENSATED_JOINT_LIMIT`。J1／J5 名义下限余量仅 0.000174°／0.011207°。 | 加入由原控制合同推导的关节修正余量并在严格 IK 后复核，r8 实际越过限位门。已补上游遗漏，不等于全姿态修正或整个任务成功。 |
| 14／10-23 06:36:06／r8 | [20261023T133606.819991Z_a9e156ed5e6046d6b4ee3143e9c66dec](/media/zhuyupei/SanStand/实验记录/Robot-Controller/grasp_records/20261023T133606.819991Z_a9e156ed5e6046d6b4ee3143e9c66dec/result_summary.json)<br>机器 `failure` | 真实响应异常＋补观控制策略覆盖遗漏 | 补偿已下发，J2 指令 +13 count、测量变化 0；最终跟随误差 0.041417 rad 超原 0.035 rad。 | 补观修正沿用接触阶段 J2／J5 保持策略，仍限 32 count 且保留位姿／视场检查。不能只归咎硬件，也不能称物理响应已修复；之后没有实际执行该修正的成功证据。 |
| 15／10-23 06:55:21／r9 | [20261023T135521.673650Z_1ac7642149c44e2f9176d514e593e05a](/media/zhuyupei/SanStand/实验记录/Robot-Controller/grasp_records/20261023T135521.673650Z_1ac7642149c44e2f9176d514e593e05a/result_summary.json)<br>机器 `failure` | 上游选位鲁棒性不足＋有效视场拒绝 | 名义边缘约 28 px、门槛 24 px；实测位置误差 17.945 mm。导引预测可降到 9.184 mm，但图像边缘不足，修正未下发。 | 将原 0.035 rad 加半 SDK count 的允许误差范围纳入选位和严格 IK 验收，继续要求 24 px。r10／r11 实测偏差下站点通过是局部实机证据；未使用扩大补偿草稿。 |
| 16／10-23 07:24:41／r10 | [20261023T142441.601053Z_753211d5deff4d1ab84ed6908cf2a6f8](/media/zhuyupei/SanStand/实验记录/Robot-Controller/grasp_records/20261023T142441.601053Z_753211d5deff4d1ab84ed6908cf2a6f8/result_summary.json)<br>机器 `failure` | 偏差与几何联合放置不足＋几何保守拒绝 | 32 初始桌面候选有 19 个过几何；4 个严格序列候选均在加入实测偏差后的 grasp 末端右指拒绝，高度替代仍失败，最终 `NEAR_FIELD_DIRECT_TIMEOUT`。 | 有界支撑切向侧移重新提案后重建全部阶段，3 组冻结构造链改善、1 组仍严格拒绝。新连续链 4/4 是测试断言通过，不是 4 个可抓。未执行接触，不称实物已经碰撞；全臂／实际时参／夹持待验。 |
| 17／10-23 07:57:51／r11 | [20261023T145751.745755Z_7d61acf9d8a348c3aa644202713beaad](/media/zhuyupei/SanStand/实验记录/Robot-Controller/grasp_records/20261023T145751.745755Z_7d61acf9d8a348c3aa644202713beaad/result_summary.json)<br>机器 `failure` | ROS 参数缓存新叶漏更新实现缺陷→观测站交接失配 | 主观测 30.204 s、实际 10.700 mm 偏差，站点曾通过；随后 `STATION_REQUALIFICATION_EXPIRED`。只有观察 goal，无闭爪／提起，历史手动恢复确认。 | 已证实缓存缺 stationary_temporal 造成严格摘要不一致，首次 join 无 proven parent；J6 −3 count 触发重新测量后无法登记，期限耗尽。首次新增叶改发已存在父参数，24 项相机／站交接离线通过。原错误摘要仍拒绝；修正摘要的反事实回放不能冒充历史或现场成功。 |


**三项衔接修复需要在统一报告中明确的因果与范围**

r11 的独立原始证据是 20 份站合同摘要都为 `3b550e9fdd36d36d6d97df1ae55f31b75cb95fc2bbde9f8a54d1072f70ef131f`；生产摘要函数对完整相机元数据给出 `53eb8e69b43292a25e243d3de324e0c4ae473fa4c05346203b0b607dc08ae8d9`，仅删掉 `stationary_temporal` 就精确得到旧摘要。真实 `ParamServerCache.update` 对已缓存父字典中的未知新叶会拒绝更新，master 发送具体子路径，使早订阅者长期缺此新项。当前补丁首次加入该字段时发布已存在的 `/camera/runtime_profile` 父项，后续仍精确更新叶；发布互斥锁与 cfg 同步保留。修复没有放宽摘要、有效期或站点移动门。原 J6 漂移 −0.004601942 rad（−3 SDK count）只证明需要重验，不证明物体移动。原错误合同仍应拒绝；只改摘要的回放能登记 20 个 source 并进入重新测量，后续真实 RGB-D 和现场计算耗时在原录制中不存在。三 owner 回归中的观测重建使用明确的确定性测量替身，只证明生产握手规则。证据：[独立摘要](/media/zhuyupei/SanStand/实验记录/Robot-Controller/ros_log/full_latest_gen41_restart_20261018T011222Z/gen58_resume_r1/observation_pose_fix/held_lattice_fix_r1/seed_wait_fix_r1/contact_feedback_fix_r1/actual_gen63_baseline_validation_20261023T041149Z/high_accuracy_grasp_r1/arrival_margin_repair_r1/integrated_failure_repair_r1/astra_handoff/camera_hash_independent.json)、[原时间线](/media/zhuyupei/SanStand/实验记录/Robot-Controller/ros_log/full_latest_gen41_restart_20261018T011222Z/gen58_resume_r1/observation_pose_fix/held_lattice_fix_r1/seed_wait_fix_r1/contact_feedback_fix_r1/actual_gen63_baseline_validation_20261023T041149Z/high_accuracy_grasp_r1/arrival_margin_repair_r1/integrated_failure_repair_r1/astra_handoff/r11_independent_timeline.json)、[相机／站回归](/media/zhuyupei/SanStand/实验记录/Robot-Controller/ros_log/full_latest_gen41_restart_20261018T011222Z/gen58_resume_r1/observation_pose_fix/held_lattice_fix_r1/seed_wait_fix_r1/contact_feedback_fix_r1/actual_gen63_baseline_validation_20261023T041149Z/high_accuracy_grasp_r1/arrival_margin_repair_r1/integrated_camera_station_after_r2/result.json)。

r1 历史入口确实缺少合法的 SDK handoff 张爪路径；[37 条非温度消息窗口](/media/zhuyupei/SanStand/实验记录/Robot-Controller/ros_log/full_latest_gen41_restart_20261018T011222Z/gen58_resume_r1/observation_pose_fix/held_lattice_fix_r1/seed_wait_fix_r1/contact_feedback_fix_r1/actual_gen63_baseline_validation_20261023T041149Z/high_accuracy_grasp_r1/arrival_margin_repair_r1/integrated_failure_repair_r1/astra_handoff/r1_reference_window.json)支持这一点。独立审查又发现初版修复可在捕获参考后发生 epoch 改变，helper 转为 initial positive enable，在最后发现不匹配前已发送 arm hold。该离线反例中夹爪命令为 0、arm hold 为 1，证明的是实现竞态，不证明原 r1 曾有这个副作用。最终修复让 helper 和夹爪最终提交共用冻结 epoch／words／opening，所有可写入口在短参考锁内复核；ACK 等待不持锁，保留当前 owner、反馈及 actuation 新鲜性要求，并拒绝原张开请求变成闭合。现 [262 项回归](/media/zhuyupei/SanStand/实验记录/Robot-Controller/ros_log/full_latest_gen41_restart_20261018T011222Z/gen58_resume_r1/observation_pose_fix/held_lattice_fix_r1/seed_wait_fix_r1/contact_feedback_fix_r1/actual_gen63_baseline_validation_20261023T041149Z/high_accuracy_grasp_r1/arrival_margin_repair_r1/astra_handoff_atomicity_after_r2/result.json)通过；[修复前反例](/media/zhuyupei/SanStand/实验记录/Robot-Controller/ros_log/full_latest_gen41_restart_20261018T011222Z/gen58_resume_r1/observation_pose_fix/held_lattice_fix_r1/seed_wait_fix_r1/contact_feedback_fix_r1/actual_gen63_baseline_validation_20261023T041149Z/high_accuracy_grasp_r1/arrival_margin_repair_r1/astra_handoff_epoch_before_helper_r1/result.json)仍保留。不能用早期 153 通过替代后续竞态修复，也不能把两个集合简单相加成独立用例总数。

r2 原执行未确认的中止仍然有效；反馈不连续的物理／传输根因未被本轮离线修复证明消除。另一个错误是自动收尾复用了自动运动 readiness 合同，使一个已结束、静止但 actuator 未确认的任务不能归还手动。现 `tools/grasp_attempt_boundary.py` 只验证结束、router inactive、动作无活动目标、原 owner／epoch、20 份新鲜连续静止反馈及 GUI ACK；输出明确 `automatic_motion_authorized=false`，不修改 `UNCONFIRMED`、不伪造 enabled／ready、不生成动作授权。活动、移动、过时、owner／epoch 不符、重复时间及 router 畸形继续拒绝。[34 项边界／收尾回归](/media/zhuyupei/SanStand/实验记录/Robot-Controller/ros_log/full_latest_gen41_restart_20261018T011222Z/gen58_resume_r1/observation_pose_fix/held_lattice_fix_r1/seed_wait_fix_r1/contact_feedback_fix_r1/actual_gen63_baseline_validation_20261023T041149Z/high_accuracy_grasp_r1/arrival_margin_repair_r1/integrated_manual_return_r2/result.json)证明的是该软件合同，不代表重新建立了真实 actuation 确认。

**各冻结来源的离线回执；集合不可相加为完整验收**

| 回执 | 精确结果与实测墙钟 | 能证明什么 | 不能证明什么 |
| --- | --- | --- | --- |
| [完整 r1 原回执](/media/zhuyupei/SanStand/实验记录/Robot-Controller/ros_log/full_latest_gen41_restart_20261018T011222Z/gen58_resume_r1/observation_pose_fix/held_lattice_fix_r1/seed_wait_fix_r1/contact_feedback_fix_r1/actual_gen63_baseline_validation_20261023T041149Z/high_accuracy_grasp_r1/arrival_margin_repair_r1/integrated_full_regression_r1/result.json) | 17,771 collected／17,530 pass／178 fail／63 skip；1,444.599 s（24 min 4.6 s）；源码未变 | 记录了完整请求范围的真实失败结果，所有失败和跳过继续可审计 | `passed=false`、`full_regression_passed=false`、`offline_scope_complete=false`；不能写成本轮已通过 |
| [三个几何测试文件小组](/media/zhuyupei/SanStand/实验记录/Robot-Controller/ros_log/full_latest_gen41_restart_20261018T011222Z/gen58_resume_r1/observation_pose_fix/held_lattice_fix_r1/seed_wait_fix_r1/contact_feedback_fix_r1/actual_gen63_baseline_validation_20261023T041149Z/high_accuracy_grasp_r1/arrival_margin_repair_r1/integrated_full_regression_r1/astra_geometry_readonly/geometry_test_repair_r1/pilot/result.json) | 12/12，0 skip／0 重复；47.517 s；每次一 worker | 0384／0439／0464 的修复语义分别 2／7／3 项通过，来源与外部输入结束后仍不变 | 只覆盖三个文件；排序测试使用明确拒绝替身，不能宣称真实 IK／碰撞通过；不替代完整回归 |
| [astra_handoff_atomicity_after_r2](/media/zhuyupei/SanStand/实验记录/Robot-Controller/ros_log/full_latest_gen41_restart_20261018T011222Z/gen58_resume_r1/observation_pose_fix/held_lattice_fix_r1/seed_wait_fix_r1/contact_feedback_fix_r1/actual_gen63_baseline_validation_20261023T041149Z/high_accuracy_grasp_r1/arrival_margin_repair_r1/astra_handoff_atomicity_after_r2/result.json) | 262/262，0 skip；runner 3.401 s，单 worker | 参考、张爪、手动所有权、控制器启动等 8 文件的合同和竞态边界；无重复／遗漏、源码未变、外部边界尝试 0 | ROS 真实投递时序、现场张爪、未来反馈与抓取 |
| [driver_gtests_r1](/media/zhuyupei/SanStand/实验记录/Robot-Controller/ros_log/full_latest_gen41_restart_20261018T011222Z/gen58_resume_r1/observation_pose_fix/held_lattice_fix_r1/seed_wait_fix_r1/contact_feedback_fix_r1/actual_gen63_baseline_validation_20261023T041149Z/high_accuracy_grasp_r1/arrival_margin_repair_r1/integrated_failure_repair_r1/astra_geometry/driver_gtests_r1/result.json) | 157/157，0 disabled；9＋129＋4＋15；构建 29.747 s，2 worker 执行 0.996 s | CMake/source/header/binary 对应关系已核对；仅四目标重建；隔离网络／设备并核对 XML，快照测试只用自建 loopback 假 master | 生产驱动二进制已更新（它实际未变）、当前运行实例、串口／真实反馈；无实际温度读取 |
| [astra_geometry_sequence_r1](/media/zhuyupei/SanStand/实验记录/Robot-Controller/ros_log/full_latest_gen41_restart_20261018T011222Z/gen58_resume_r1/observation_pose_fix/held_lattice_fix_r1/seed_wait_fix_r1/contact_feedback_fix_r1/actual_gen63_baseline_validation_20261023T041149Z/high_accuracy_grasp_r1/arrival_margin_repair_r1/astra_geometry_sequence_r1/result.json) | 4/4，0 skip；16.912 s，单 worker | 同一 r10 场景四方向，原 4 组拒绝；侧移后的构造预抓取→保持轴接近→接触连续链 3 改善、1 正确保留拒绝；生产几何，无成功碰撞回执替身 | 原 MoveIt 路径、全臂连续碰撞、真实时间参数、实物夹持；4 个测试通过不等于 4 个抓取可行 |
| [integrated_contact_curves_r1](/media/zhuyupei/SanStand/实验记录/Robot-Controller/ros_log/full_latest_gen41_restart_20261018T011222Z/gen58_resume_r1/observation_pose_fix/held_lattice_fix_r1/seed_wait_fix_r1/contact_feedback_fix_r1/actual_gen63_baseline_validation_20261023T041149Z/high_accuracy_grasp_r1/arrival_margin_repair_r1/integrated_contact_curves_r1/result.json) | 4/4，0 skip；4.595 s | 原 17 航点抓取段按通用侧移重解 IK、零速度连续曲线、名义／预测指令两条完整抓取段；3 改善、1 拒绝 | 观测→预抓取／approach 全链、全臂和实机；与上一行是不同范围但同源场景 |
| [integrated_camera_station_after_r2](/media/zhuyupei/SanStand/实验记录/Robot-Controller/ros_log/full_latest_gen41_restart_20261018T011222Z/gen58_resume_r1/observation_pose_fix/held_lattice_fix_r1/seed_wait_fix_r1/contact_feedback_fix_r1/actual_gen63_baseline_validation_20261023T041149Z/high_accuracy_grasp_r1/arrival_margin_repair_r1/integrated_camera_station_after_r2/result.json) | 24/24，0 skip；6.113 s，2 worker | 真实 ROS 参数缓存类、首次／后续发布、原失败摘要应拒绝、修正摘要能登记和请求重验、三 owner 握手 | 原历史 r11 通过、实际新增 RGB-D、长期站点有效、接触路径 |
| [integrated_manual_return_r2](/media/zhuyupei/SanStand/实验记录/Robot-Controller/ros_log/full_latest_gen41_restart_20261018T011222Z/gen58_resume_r1/observation_pose_fix/held_lattice_fix_r1/seed_wait_fix_r1/contact_feedback_fix_r1/actual_gen63_baseline_validation_20261023T041149Z/high_accuracy_grasp_r1/arrival_margin_repair_r1/integrated_manual_return_r2/result.json) | 34/34，0 skip；0.696 s | 有效中止后无动作地归还手动的边界，保留未确认状态及严格静止／owner／epoch 条件 | r2 的反馈异常已消除、actuation 已恢复 |
| [astra_runtime_integrated_tools_r1](/media/zhuyupei/SanStand/实验记录/Robot-Controller/ros_log/full_latest_gen41_restart_20261018T011222Z/gen58_resume_r1/observation_pose_fix/held_lattice_fix_r1/seed_wait_fix_r1/contact_feedback_fix_r1/actual_gen63_baseline_validation_20261023T041149Z/high_accuracy_grasp_r1/arrival_margin_repair_r1/astra_runtime_integrated_tools_r1/result.json) | 107/107，0 skip；0.994 s | 启动／运行辅助工具的离线用例，源码未变、外部边界尝试 0 | 真实启动、服务注册、GUI 流畅度和当前实例依赖 |
| [ancillary_camera_trace_r1](/media/zhuyupei/SanStand/实验记录/Robot-Controller/ros_log/full_latest_gen41_restart_20261018T011222Z/gen58_resume_r1/observation_pose_fix/held_lattice_fix_r1/seed_wait_fix_r1/contact_feedback_fix_r1/actual_gen63_baseline_validation_20261023T041149Z/high_accuracy_grasp_r1/arrival_margin_repair_r1/integrated_failure_repair_r1/ancillary_camera_trace_r1/result.json) | 退出码 0；4.051 s | 相机 native 辅助链离线通过；主代理核对 14/14，bwrap 网络与设备隔离，硬编码 /tmp 绑定外盘临时目录 | 实际相机采集与延迟／负载 |
| [ancillary_model_paths_r1](/media/zhuyupei/SanStand/实验记录/Robot-Controller/ros_log/full_latest_gen41_restart_20261018T011222Z/gen58_resume_r1/observation_pose_fix/held_lattice_fix_r1/seed_wait_fix_r1/contact_feedback_fix_r1/actual_gen63_baseline_validation_20261023T041149Z/high_accuracy_grasp_r1/arrival_margin_repair_r1/integrated_failure_repair_r1/ancillary_model_paths_r1/result.json) | 11/12，通过 URDF 6/6、MJCF 5/6；退出码 1 | 单独保留外围失败：注册路径 `Bessica_D_v1_0_covered_interactive.xml` 与磁盘 `Bessica_D_v1_0_covered_Interactive.xml` 大小写不一致；未修改 | 不能写全仓无故障；该模型不是本次 Alicia 50 mm 启动模型，不冒充本次抓取失败根因 |

上述分组回执只覆盖其声明范围；原完整 r1 明确失败，新增小组通过不能替代同一最终源码快照的必要完整统一回归，也不能将历史 3,251 pass／32 skip 当成本次最终代码已通过。中间失败回执保留，例如初版交接 167/169 和相机组 21/23；后续结果更新软件状态，但不删除初始缺陷证据。驱动 gtest 固定协议单元样本中包含温度字段，未读取实际机械臂温度，不进行温度软件反应或失能。

[远端健康回执](/media/zhuyupei/SanStand/实验记录/Robot-Controller/ros_log/full_latest_gen41_restart_20261018T011222Z/gen58_resume_r1/observation_pose_fix/held_lattice_fix_r1/seed_wait_fix_r1/contact_feedback_fix_r1/actual_gen63_baseline_validation_20261023T041149Z/high_accuracy_grasp_r1/arrival_margin_repair_r1/integrated_failure_repair_r1/astra_runtime/configured_remote_health_r1/result.json)在 2026-10-24 02:15:30 UTC 获 HTTP 200、protocol v3 与候选字段声明；报告本身仍为 `current_node_dependency_ready=false`、prediction_requests=0。只能称当时该配置地址的健康响应成功。主代理启动本轮节点后须读取其实际服务地址、绑定启动实例，并在自动尝试前重验依赖，不能把这份独立健康响应提升为当前实例已就绪。

**完整 r1 的三个几何测试修复为何成立**

本组只修改三个测试文件，未改生产几何、碰撞余量、图像门限、候选算法或 runner；原 6 个失败断言、冻结输出及精确差异都保留。其余 172 个原失败不由本组修复结论覆盖。原 SHA／新 SHA 和补丁见[补丁回执](/media/zhuyupei/SanStand/实验记录/Robot-Controller/ros_log/full_latest_gen41_restart_20261018T011222Z/gen58_resume_r1/observation_pose_fix/held_lattice_fix_r1/seed_wait_fix_r1/contact_feedback_fix_r1/actual_gen63_baseline_validation_20261023T041149Z/high_accuracy_grasp_r1/arrival_margin_repair_r1/integrated_full_regression_r1/astra_geometry_readonly/geometry_test_repair_r1/patch_receipt.json)、[精确补丁](/media/zhuyupei/SanStand/实验记录/Robot-Controller/ros_log/full_latest_gen41_restart_20261018T011222Z/gen58_resume_r1/observation_pose_fix/held_lattice_fix_r1/seed_wait_fix_r1/contact_feedback_fix_r1/actual_gen63_baseline_validation_20261023T041149Z/high_accuracy_grasp_r1/arrival_margin_repair_r1/integrated_full_regression_r1/astra_geometry_readonly/geometry_test_repair_r1/geometry_tests.patch)；完整论证见[失败归因与验证](/media/zhuyupei/SanStand/实验记录/Robot-Controller/ros_log/full_latest_gen41_restart_20261018T011222Z/gen58_resume_r1/observation_pose_fix/held_lattice_fix_r1/seed_wait_fix_r1/contact_feedback_fix_r1/actual_gen63_baseline_validation_20261023T041149Z/high_accuracy_grasp_r1/arrival_margin_repair_r1/integrated_full_regression_r1/astra_geometry_readonly/geometry_test_repair_r1/failure_attribution_and_validation.md)。

| 原完整 r1 文件／失败数 | 原断言与已证实差异 | 保留的当前测试契约及边界 |
| --- | --- | --- |
| file_0384／test_gen8_precompute_gen20_equivalence.py／2 | 旧生成器被当作本轮全部算法的 oracle；强曝光目标、同方向合格种子与关节余量改变后，两个模式均由旧 3 个候选变为当前 4 个，并新增到位余量／种子审计字段。 | 对同一当前算法，将真实缓存与只替换 proposal 支撑界缓存的独立原公式比较，全部 rows＋report 序列化字节必须相等；不删除新字段。冻结旧生成器 SHA、完整旧结果和字段差异仍保存为历史诊断，不要求所有主动改变的算法完全等价。 |
| file_0439／test_observation_prism_centre_preference.py／3 | 固定优化点 40±0.01 px、旧相对扰动下所有新候选必须通过，以及所有 tier 都优化位移的旧预期均不成立。当前环境中的旧 oracle 首点也为 40.033972135 px，当前为 40.033972037 px。 | 同方向比较居中收益，保持该历史输入 36 px 门限＋4 px proposal 余量；baseline 按真实测量起点优化位移、refinement 按有界曝光收益核验。旧扰动仍有严格拒绝；没有放宽 40 阈值、生产 24 px 门限或错误盒。 |
| file_0464／test_recorded_endpoint_hint_coverage.py／1 | fixture 的 source 始终有效、没有 incumbent，却要求旧 4 次软配额；当前发现阶段会遍历这个有限输入集合（220），比较配额在合格 incumbent 后才启动。 | 集合大小从冻结输入推导，核验完整覆盖、无重复、正提示先检查、严格拒绝保留、无 incumbent／无有效发布。严格碰撞拒绝是明确的测试替身，证明调度和权属，不能证明真实几何可行。 |

0384 的独立原公式在两模式分别调用 1578／423 次，完整输出与当前缓存逐字节相等；两次原断言诊断仍保留 2 failed 的原结果。旧生成器对照共用本轮依赖，不冒充完整历史 GEN8 环境。字段差异见[对齐差异](/media/zhuyupei/SanStand/实验记录/Robot-Controller/ros_log/full_latest_gen41_restart_20261018T011222Z/gen58_resume_r1/observation_pose_fix/held_lattice_fix_r1/seed_wait_fix_r1/contact_feedback_fix_r1/actual_gen63_baseline_validation_20261023T041149Z/high_accuracy_grasp_r1/arrival_margin_repair_r1/integrated_full_regression_r1/astra_geometry_readonly/geometry_test_repair_r1/aligned_field_differences.json)。其中 centered 的一个 tier2 候选只达到约 4.862 mm 预测增益，虽在请求约 6.2 mm 的强搜索中得到，也不能把 tier2 标签写成达到 6.2 mm。

0439 继续保留旧 probe 的不合格事实：四个当前候选施加同一旧相对误差后，边距约为 42.6774、17.3462、32.7304、18.4280 px；旧测试默认 24 px 下 2 通过／2 拒绝，按该 source 自己的 36 px 下 1 通过／3 拒绝。独立投影已知越界时要求生产验证器继续抛出 image-margin 错误，合格变换也保留。该 fixture 只传 `joint_error_bounds_rad`，未传 `endpoint_error_bounds_rad`，报告为 `arrival_error_box_required=false`；其旧 probe 绝不能作为鲁棒到位验收。完整候选语义对照使用控制时钟，也不能拿 elapsed=0 证明实际 2 s 性能。[旧扰动回执](/media/zhuyupei/SanStand/实验记录/Robot-Controller/ros_log/full_latest_gen41_restart_20261018T011222Z/gen58_resume_r1/observation_pose_fix/held_lattice_fix_r1/seed_wait_fix_r1/contact_feedback_fix_r1/actual_gen63_baseline_validation_20261023T041149Z/high_accuracy_grasp_r1/arrival_margin_repair_r1/integrated_full_regression_r1/astra_geometry_readonly/geometry_test_repair_r1/pilot/case_01/pytest_tmp/test_recorded_relative_error_r0/historical-probe.json)

真实调用路径静态复核仍显式从 controller constraints 计算 `observation_goal_error_bounds`，传入 `endpoint_error_bounds_rad`，严格 IK 后还有独立 reserve 复核；本轮没有用测试替身替换这些生产门。原完整 r1 的 `test_reachable_observation_arrival_reserve.py` 对应 12 项通过，覆盖三组冻结场景及缺关节／配置／模型、source/config 改变、旧边缘和 RGB 孔等拒绝；这才是对应原误差范围的离线证据，仍不代表硬件到位或完整 MoveIt 轨迹。

0464 相关负例在原完整 r1 中已只读核对：file_0316 的 source reserve 失效／未来源时间 × 有无 incumbent 四项，以及 owner stop／epoch、原比较窗口与 source 改变均通过；file_0020 的快慢成本配额、strict／view／following／arrival-reserve 四种后继拒绝、incumbent 后源过期也通过；file_0016／0626 保留无效票据或跟随失败不能创建 incumbent。没有通过删除共享预算或 source 时效来满足 220 覆盖。

最新三文件小组单 worker、每进程一 CPU、nice19，bwrap 隔离网络／设备并将可写临时目录放在外盘；共 12 项，无重复，边界／来源违规均 0。Python 进程实测 user 22.493449 s、system 5.001988 s，最大 RSS 188588 KiB，墙钟 47.517 s。冻结 155 个实际导入输入；相对原 r1 变化的是这三个测试及另一代理的共享 fixture 测试，清单见[来源记录](/media/zhuyupei/SanStand/实验记录/Robot-Controller/ros_log/full_latest_gen41_restart_20261018T011222Z/gen58_resume_r1/observation_pose_fix/held_lattice_fix_r1/seed_wait_fix_r1/contact_feedback_fix_r1/actual_gen63_baseline_validation_20261023T041149Z/high_accuracy_grasp_r1/arrival_margin_repair_r1/integrated_full_regression_r1/astra_geometry_readonly/geometry_test_repair_r1/pilot/refreshed_source_inputs.json)。未把外层 bwrap 近零 CPU 当成实际负载，也不把相邻代理的小组结果相加为统一验收。

**几何与选位的泛化证据和剩余缺口**

r10 侧移按原失败的同 IK 终点、当前实测偏差和支撑面切向投影生成中点放置提案，所有几何和路径门继续保留。它是可复用的重新规划，不按本次候选编号放行，不改物体尺寸或夹爪模型。但正例仍来自同一场景四方向，常偏差预测不能担保新反馈。构造链中部分动作达到 32 count，approach 最薄位置余量约 0.0386 mm；不应把它写成充足现场余量。`gripper_target_overlap/no_sufficient_axis` 是保守分离证明失败，不是全网格相交证明，更不是已执行实物碰撞。

原始 [r10 严格预检](/media/zhuyupei/SanStand/实验记录/Robot-Controller/ros_log/full_latest_gen41_restart_20261018T011222Z/gen58_resume_r1/observation_pose_fix/held_lattice_fix_r1/seed_wait_fix_r1/contact_feedback_fix_r1/actual_gen63_baseline_validation_20261023T041149Z/high_accuracy_grasp_r1/arrival_margin_repair_r1/supplemental_view_r10/contact_diagnosis/failed_prechecks.json)和[首条曲线回放](/media/zhuyupei/SanStand/实验记录/Robot-Controller/ros_log/full_latest_gen41_restart_20261018T011222Z/gen58_resume_r1/observation_pose_fix/held_lattice_fix_r1/seed_wait_fix_r1/contact_feedback_fix_r1/actual_gen63_baseline_validation_20261023T041149Z/high_accuracy_grasp_r1/arrival_margin_repair_r1/supplemental_view_r10/contact_diagnosis/first_curve_replay.json)保存了 17 点 grasp 段；原 pregrasp／approach 只留下摘要与 hash，缺少可直接重放的完整原航点。本轮新[构造链证据](/media/zhuyupei/SanStand/实验记录/Robot-Controller/ros_log/full_latest_gen41_restart_20261018T011222Z/gen58_resume_r1/observation_pose_fix/held_lattice_fix_r1/seed_wait_fix_r1/contact_feedback_fix_r1/actual_gen63_baseline_validation_20261023T041149Z/high_accuracy_grasp_r1/arrival_margin_repair_r1/integrated_failure_repair_r1/astra_geometry/chain_probe_result.json)在原 IK 分支上重解侧移后的预抓取，用生产保持轴选择器、J2／J5 保持与 32 count 边界生成零速度航点曲线，再从预测 approach 终点接上 grasp，对名义／预测指令的全部构造段调用连续 Link6／7／8 几何检查。它保留原 4 组拒绝，侧移后 3 组全构造段通过、1 组仍在名义 grasp 左指拒绝；没有用模拟的成功碰撞回执放行。该证据明确 `whole_arm_moveit_checked=false`、`original_complete_paths_replayed=false`、`original_timing_reproduced=false`、`execution_authorized=false`。它不是原 MoveIt 轨迹的成功重放，也不是全臂连续碰撞／实际时参认证。

原 10 mm 预抓取、6 mm approach、5° 姿态和 32 count 限制未放宽，部分解紧贴边界；最薄约 0.0386 mm 是 **approach 位置误差离验收阈值的余量**，不是夹指与物体的碰撞间隙。新反馈与真实执行必须重新核验，不能把常偏差模型等同于未来控制响应。完整链回放仅覆盖同一场景四方向（3 组改善、1 组拒绝）及同一约 49.8 mm 开口，未补出不同尺寸／姿态／可行开口的完整正例链。[回归测试](/home/zhuyupei/alicia_wa_full/.worktrees/protocol-v3-upgrade/src/alicia_flexible_grasp_supervisor/tests/test_contact_lateral_sequence_replay.py)、[冻结夹具](/home/zhuyupei/alicia_wa_full/.worktrees/protocol-v3-upgrade/src/alicia_flexible_grasp_supervisor/tests/fixtures/contact_lateral_sequence_20261023.json.gz)

已有测试代码覆盖物体尺度（到位范围 0.6/1/1.6、双侧收益 0.5/1/1.7）、姿态／刚体变化、四支撑法向及多种偏差、真实 CAD 开口 0/0.1/23/49.8/50 mm、25 mm 侧移负例、2 倍目标继续拒绝、无效来源／epoch／模型／数值及未支持 CAD 合同、端点安全但路径内部碰撞和侧移后仍碰撞的负例。这里是已审阅的覆盖范围，不代表本次封稿重新运行这些测试；已存在测试也不等于修复后完整回归已经通过。仍缺不同物体尺寸和不同可行开口的侧移正例完整链；真实模型严格绑定不能宣称适用任意夹爪。详细函数／测试索引见 [独立几何审计](/media/zhuyupei/SanStand/实验记录/Robot-Controller/ros_log/full_latest_gen41_restart_20261018T011222Z/gen58_resume_r1/observation_pose_fix/held_lattice_fix_r1/seed_wait_fix_r1/contact_feedback_fix_r1/actual_gen63_baseline_validation_20261023T041149Z/high_accuracy_grasp_r1/arrival_margin_repair_r1/integrated_failure_repair_r1/astra_geometry/geometry_review.md)。

目前视角收益按已测对侧跨度裁剪，修正了拿整物体高度代表双侧信息的问题；但收益仍是侧面曝光代理量，未按对侧绝对高度区间、遮挡和深度可测性证明共同接触带。这个限制已明确，不将它冒充已证实实现错误；也不应仅凭更大的 mm 增益继续称问题解决。本轮不扩展新变体：先用同一实例验证新鲜观测／身份／配准→共同接触带→侧移重建→完整预抓取／保持轴接近／接触→发布前 owner／epoch／源／模型／开口绑定→真实到位／夹持。若再明确停在共同带不足，再依据已测对侧高度和可见性设计一般化收益，不捏造隐藏面或固定高度。

**封稿时的独立生产几何只读复核**

本次没有发现新的、可由已读代码证明的碰撞门放宽或旧 verdict 被直接当作执行授权；这个结论仅限以下读取范围，不是整体正确性证明。源码 hash 随本文的 [manifest](/media/zhuyupei/SanStand/实验记录/Robot-Controller/ros_log/full_latest_gen41_restart_20261018T011222Z/gen58_resume_r1/observation_pose_fix/held_lattice_fix_r1/seed_wait_fix_r1/contact_feedback_fix_r1/actual_gen63_baseline_validation_20261023T041149Z/high_accuracy_grasp_r1/arrival_margin_repair_r1/integrated_failure_repair_r1/astra_geometry/final_report_merge_manifest.json)保存，不启动节点／相机／机械臂，不读温度，不新增测试负载。

| 读取的生产路径 | 静态核验到的保护 | 未由此证明的部分 |
| --- | --- | --- |
| [侧移提案](/home/zhuyupei/alicia_wa_full/.worktrees/protocol-v3-upgrade/src/alicia_flexible_grasp_supervisor/src/alicia_flexible_grasp/grasp/contact_lateral_placement.py) | 同 plan／source／model／epoch 与原失败终点绑定；只有 predicted-command 终点目标拒绝才提案；按实测偏差的支撑切向中点平移，保持朝向及支撑法向高度，计入原 refinement 总位移限制；无新授权。 | 平移启发式不保证最优、保持全部旧候选或适用任意模型；固定偏差不证明后续反馈。 |
| [预检与连续检查](/home/zhuyupei/alicia_wa_full/.worktrees/protocol-v3-upgrade/src/alicia_flexible_grasp_supervisor/src/alicia_flexible_grasp/robot/contact_sequence_precheck.py)、[几何守卫](/home/zhuyupei/alicia_wa_full/.worktrees/protocol-v3-upgrade/src/alicia_flexible_grasp_supervisor/src/alicia_flexible_grasp/robot/observation_path_guard.py) | terminal diagnostic 必须对应 grasp 的预测指令最后一点；端点快检只用于拒绝，未拒绝的路径仍要连续几何、补偿／retime 一致性和原碰撞检查。 | gripper 连续证明不能外推为全臂连续证明；线性采样的全臂服务调用也不是所有关节连续扫掠的形式证明。 |
| [重建／最终复核入口](/home/zhuyupei/alicia_wa_full/.worktrees/protocol-v3-upgrade/src/alicia_flexible_grasp_supervisor/scripts/remote_grasp6d_node.py) | recipe 绑定 prepared/request/phase/deadline、原 plan 和参数；重建所有 poses、登记几何、开口、接触证据、plan hash 与完整严格序列；发布前复核，不累积偏移绕过总界。 | 当前将侧移插到第一位后仍最多四项，可能排掉原末位高度备选，未穷尽可行空间。 |
| [到位误差范围](/home/zhuyupei/alicia_wa_full/.worktrees/protocol-v3-upgrade/src/alicia_flexible_grasp_supervisor/src/alicia_flexible_grasp/robot/observation_arrival_reserve.py)、[真实调用](/home/zhuyupei/alicia_wa_full/.worktrees/protocol-v3-upgrade/src/alicia_grasp_modes/scripts/mode_aware_remote_grasp6d.py) | 由原 controller goal 误差加半 SDK count 构造原误差盒；24 px 视场底线保留，冻结 RGB／几何域及模型／source，严格解后再次核验；缺字段或来源改变拒绝。 | 没有硬件校准、未来跟随、真实相机时效及现场全姿态认证。 |

有限搜索的新增覆盖缺口需单列：侧移进入四次预算后，若原来有四个高度提案，最后一个会被截掉。[现有 admission 测试](/home/zhuyupei/alicia_wa_full/.worktrees/protocol-v3-upgrade/src/alicia_flexible_grasp_supervisor/tests/test_contact_lateral_placement_admission.py)证明侧移拒绝后仍会尝试下一高度、总数不超过四，但没有覆盖“被截掉的末位恰是唯一可行高度”。这是代码中明确的预算／覆盖取舍，尚无现场反例；不能写成保留了所有旧高度备选，也不能据此断言已发生新的现场回归。本轮不扩大生产补丁。后续若发生相应失败，最小一般化验证是冻结两种提案族共同输入，构造末位唯一合格的反例，检查族间预算分配和拒绝后的覆盖，不按本次候选号硬编码或简单扩大时限。

视角收益的覆盖缺口也继续保留：[跨度实现](/home/zhuyupei/alicia_wa_full/.worktrees/protocol-v3-upgrade/src/alicia_grasp_modes/src/alicia_grasp_modes/observe_return_visual.py)限制了整物体高度对成对信息的夸大，但对侧绝对高度区间只核对与 span 一致，未参与重叠／遮挡／深度可测性目标；[对应测试](/home/zhuyupei/alicia_wa_full/.worktrees/protocol-v3-upgrade/src/alicia_grasp_modes/tests/test_observation_shared_band_gain.py)明确让相同跨度平移到不同高度时增益不变。因此本轮支持“约束内视角搜索改善”，不支持“共同接触带已预测成立”。下一次真实观测若仍停在共同带不足，应使用独立实测对侧高度区间与可见性构造一般化收益及反例，保持真实登记后接触门；不能在末端侧移处伪造缺失面或固定可抓高度。

**原始审计片段封稿时的待办状态（历史截点，现状见文首）**

| 环节 | 当前证据 | 尚待证明／动作顺序 |
| --- | --- | --- |
| 最终源码统一验收 | 原完整 r1 失败、最新三文件小组通过；各自来源与范围可审计 | 主代理完成必要完整统一回归，保留跳过、外围失败与受限范围，不用分组数量替代 |
| 节点与 GUI 启动 | 本文没有启动；旧结果只代表其当时版本 | 主代理启动各节点与上位机，先保持手动，确认同一实例配置、服务注册及远端协议依赖 |
| 当前目标对准与首次任务 | 最新用户要求修复后先启动，再由用户对准 | 等用户对准后才进入抓取验证；不额外要求人工现场拍照，正常感知／必要补观继续 |
| 观测站长期交接 | r11 根因与软件修复已有证据 | 在真实负载、新鲜图像、消息顺序与原期限中完成首次 join／重新验收，并记录各 owner 的状态 |
| 路径与执行 | 有连续 Link6/7/8 几何构造链，不足以证明全臂 | 实际 MoveIt 全臂路径、实际时间参数、补偿后路径、真实控制响应、执行前新鲜绑定及阶段期限仍按原合同检查 |
| 成功结论 | 曾有单视角人工确认夹持；本轮无补观实物成功 | 用真实执行与用户／传感证据区分闭爪接受、夹持确认、提起；不能把未来成功回填到 16 个历史失败 |
| 持续未闭环事项 | 早期 TARGET_CHANGED 具体机制、r2 底层反馈不连续、r8 修正物理响应、泛化正例链不足 | 明确留存为待验证／待定位，不以软件修复或后续手动恢复标记全部解决 |

本次封稿仅新增本报告及伴随 manifest；17 份原 result_summary 的 SHA256 重新核对均与原清单相同，机器结果仍为 16 failure／1 unknown。原始结果、正式项目文档、源码、运行状态未被本次整理更改。主报告合并时须另行填入最终统一回归及实际启动结果，不将本片段的待验证项自动改成完成。
