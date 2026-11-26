# GEN61 原站位期限内的不足种子帧拒绝

状态：正式专项 1,024 项和完整 10,149 项均通过；GEN61 三个计算节点已部署并独立验收，14 个其他节点保持原实例。首次新录制在预加载启动阶段中断，未提交新选择或执行抓取；未实物抓取成功。候选为 `.runtime/gen61_seed_wait_candidate_r1`，从已验收 GEN60 的 1,109 项冻结输入复制。实验根目录为 SanStand `ros_log/full_latest_gen41_restart_20261018T011222Z/gen58_resume_r1/observation_pose_fix/held_lattice_fix_r1/seed_wait_fix_r1/`。

GEN60 实际失败来源 `1792649243704485416` 的正常 RGB 精化成功，但固定站位模板 IoU 未达到原 0.85；完整来源恢复检查中的第二个 raw-only 区域有 96 个测量点、38 个侵蚀内点、18 个可靠前景，未达到原 25 门限。旧接口的普通异常升级为永久目标丢失。仅忽略该异常的诊断反事实仍被独立来源组件重叠及固定模板拒绝，不是允许放行的方案。

候选保持全部种子、几何、轮廓、归属和碰撞门限。只有当前来源 raw-only 核心不足转换为携带实际计数、区域哈希及来源戳的窄类型错误；原 native、合并 RGB、独立物体和桥接错误继续拒绝。当前整帧发布 false object、空 mask 和明确的 `station_measurement_pending` / `station_seed_measurement_insufficient` 状态，不提交参考、几何、READY、ACK 或可执行计划。感知、远端和任务消费者只能在已注册父合同原有 ROS 绝对期限和单调时钟期限内保留身份，后续新测量仍须完成原全部资格检查。

冻结实际 RGB-D 重放 `recorded_rejection_r3/result.json` 通过，SHA256 `4792fce77c6a0dd0fb773ce8c9d9efccd2cc09c4aa22faec569c1bfdb86b7fe5`，实测 4.083 秒。三个原参考掩码逐像素相同，失败来源普通精化的六项在线指标一致，五次种子调用的输入和中间数组逐字节一致；同一第二区域仍拒绝整帧，仅错误类型与可核计数改变，未进入合并 RGB 精化。此检查未初始化 ROS 或触及硬件，不证明三方运行时交接。

重放 r1、r2 的原失败保留：诊断命令使用 `PYTHONNOUSERSITE=1`，选中系统 NumPy 1.17.4 / OpenCV 4.2.0；先出现比较 API 不兼容，随后与旧离线重放的严格浮点数组比较不同。r3 使用旧离线重放的 NumPy 1.24.4 / OpenCV 4.13.0，保持项目 SDK 2.56.5 和逐字节比较，未放宽断言。这只证明相同离线库之间的数值一致，不能把它称为实际节点的数值环境。

读取实际节点环境与已加载模块后，确认 unknown、remote、task 使用 `PYTHONNOUSERSITE=1` 的系统数值库。因此另外在 NumPy 1.17.4 / OpenCV 4.2.0、项目 SDK 2.56.5 下分别重放 GEN60 基线和 GEN61 候选。`recorded_runtime_baseline_r1/result.json`（SHA256 `438563f329b9d30e68b3bc8dbcbca5c3fb24646288cf581238ef73368e87003c`）与 `recorded_runtime_candidate_r1/result.json`（SHA256 `69d4ffa0c92d9794c1aebb5befd2223f3b760ad13df90dce58fb739e3339032c`）均通过。候选实测 4.168 秒，三个参考掩码与在线记录一致，五次核心调用的输入和中间数组与同环境基线逐字节一致；仍是整帧拒绝，仅窄错误类型改变。实际节点的环境未修改，这仍不等同真实三方交接。

同一录制的后续真实来源 `1792649244237583160`、`1792649244372374773` 在冻结原 anchor、last-good 和模板下，正常 primary 外观检查分别得到 IoU 0.8547815820543093、0.8525641025641025，均通过原门限。它们已越旧几何有效期，仍位于原身份期限内，不能复用旧几何或把离线通过记作现场交接成功。证据为兄弟目录 `actual_attempt_r1/later_source_replay_r1/result.json`，SHA256 `66c6f0b76a5e3fd8660b22e2e936f4c235fbe4fd6aaed89431742a274865edaa`。

针对性 pilot_r1 为 66 项中 49 通过、17 失败，16 项是新测试对核心计数或状态字段的错误假设，修正测试后 pilot_r2 为 65/66。剩余一项是 A 坏帧 object/mask 已到但 status 晚到，后续 B 和新 READY 不得吞掉 A 的义务；补齐 A 状态后远端仍被过早退役，尚待修复。原失败与冻结快照保留，未修改历史测试或门限。

用户先要求暂停，已中断原三个代理并确认本轮 GEN61 离线 Python 任务无残留，记录于 `user_pause_r1/`。随后用户明确恢复并要求三个 Astra/max 子代理，已分别启动修复、回归和独立审查代理，记录于 `user_resume_astra_max_r1/`。该暂停/恢复记录形成时尚未部署或启动完整回归；后续结果见文末。

恢复后的 pilot_r3 已通过原 66 项；新增 18 种缺失 topic 与 READY 到达顺序及 3 项过期安全边界也通过，87 项精确并集无重复遗漏。回执为 `pilot_r4_new/disjoint_targeted_receipt.json`（SHA256 `b4e09b85fe51d967afc9793470db3a2187947f7d6a9cbfa985971ceb2e9e7756`）。原故障是把等待旧消息时的正向 READY 片段也推进了拒绝 cutoff，已在候选修正。但过期安全用例只证明未放行旧几何：父 5 秒身份期限仍有效时，remote 会因缓存 READY 超过自身 0.8 秒而保守退役，不能称完整等待恢复成功。此因果承接边界及首次 typed 状态前的有限缓存容量正在继续修复和诊断。

`recorded_later_numeric_recovery_r2/` 在实际节点的 NumPy 1.17.4 / OpenCV 4.2.0 环境下，用冻结原 anchor、last-good 和站位模板检查两帧真实后续 RGB-D。原 producer 数值恢复方法的函数体未经修改，候选唯一性、当前支撑面审计、支撑平面与原轮廓一致性、last-good 掩码 IoU 及固定模板外观门均通过；两帧 last-good IoU 为 0.9885282871 和 0.9930124988，单帧实测约 1.12 秒的完整离线重建含多个历史参考帧，不能当成在线单帧处理耗时。方法经 AST 提取执行，作用域、图像桥和历史时钟为明确的离线适配，不证明实际所有权、期限或三方交接。r1 的相对导入命名空间错误和原结果完整保留，r2 仅补齐原模块名，未改变函数体或数值门限。

当前候选已修复过期缓存的因果承接：每个既有有界失败记录只保存一份实际接收并校验的恢复声明，声明只证明恢复链的因果关系。缓存帧过期后不采用其几何；后续新帧必须与该声明及原父合同精确连接，并通过原全部当前测量、反馈、所有权和双时钟检查。首次 typed 状态前，普通对象/掩码缓存若将静默淘汰未配齐的失败来源，则立即拒绝。保留 remote 64、task 16 的历史上限，达到上限仍关闭本次恢复，不宣传无限连续恢复，也不删除迟到矛盾证据。独立审查汇总为 `release_review_r1/result.json`，SHA256 `a93b3d5e4cbcc265fc3f6dcaf0061b83cfa060bf923461f7d07969ec1eb3147c`。

最终新增专项为 105 项（seed 17、station 88）。r5/r6/r7/r8 的原失败和新测试假设修正回执保留：完成历史达到既有容量上限应拒绝；任务消费者对证据不完整可保持原期限内 pending；目标退役后普通 raw 观测缓存允许更新，但站位注册、计划权限和执行 provenance 必须继续拒绝。没有把这些新测试的过强终态假设写入生产代码。最终定向状态清单为 `pilot_r9_terminal_gates/handoff_case_status.json`，正式统一候选验证以随后 focus 为准。

正式冻结闭包 `verification/freeze_r1/manifest_closed.json` SHA256 `df01964c58063e6ee52b3d12c986fde49e57b4a7f0cf7c593596a2d453a68b02` 保留全部原 10,044 项历史用例和原测试字节，收集新增 105 项。`verification/focus_r1/result.json` SHA256 `512fa4dfe297a5a463ee6aa8820102a549688fd900a53439a67d1574dd210ac2` 为 1,024/1,024，通过且无失败、错误或跳过；含全部新增专项，6 个单线程分组实测 86.822 秒，来源/范围/导入隔离核验通过，无越界调用、异常导入或残余进程。采样峰值 RSS 合计约 1.80 GiB（共享页可能重复计数），主机可用内存最低约 6.60 GiB。完整回归的最终结果见下。

完整回归 `verification/full_r1/result.json` SHA256 `d1fc1834925993867cfca5a8c44b60e86c22fd4fd4223b7cdacfae366e0242e0` 为 10,149/10,149，通过且无失败、错误、跳过、重复或遗漏，6 个单线程分组实测 425.876 秒；pytest 子进程 CPU 累计 2,322.075 秒。独立核对原 10,044 项与新增 105 项精确并集、354 个测试文件、来源及导入闭包，所有测试进程已退出。没有把历史耗时当成当前加速收益。

`runtime_reload_r1/result.json` 完成感知、远端和任务三个计算节点替换，驱动、上位机、网关等 14 个实例保留。`runtime_reload_r1/acceptance/result.json` SHA256 `472b99ebf4c6b3a8665a76f5c417e2748a3d09186ab84599ea46a399954c7a86` 独立验收通过：手动空闲、20 个稳定 SDK 样本、原 epoch/selection4、CONFIRMED、当前相机及与新远端实例启动配置绑定的健康响应均通过。部署和验收没有运动或自动模式切换，不代替当前画面清场和真实抓取。发布索引 `verification/gen61_release_manifest.json`（上层 N 路径）SHA256 `f233ba3a41dca9632a13e084b24c5a0c434c70ba0c28f38aeba369ecfb3c17e9`。

启动前复查发现新入口中的采图/回执摘要仍是旧 GEN60 值，原“标识替换后字节一致”检查未覆盖重命名后应更新的摘要。`attempt_entry_pin_fix_r1/` 保留原入口与精确两常量修改回执；新入口 SHA256 `aa0936f7953d71d22253c9d248d37348446901951d1109e1c932f994e0d4e57f`。该修正不改变生产或运动门，后续须核对整个入口依赖闭包。

待完成：新现场画面、当前依赖与真实新输入交接/抓取验证。用户要求修复验证完成后交由 GPT-6.1-sol、极高推理档按最新最小回溯规则清理 SanStand，已记录于 `user_after_repair_cleanup_request.json`，当前尚未启动该清理。

真实启动 r1 的新画面和 20 SDK、当前远端依赖、原自动模式边界门均通过，但 root 外层启动命令仅转移了 Python/库路径，漏传 ROS_PACKAGE_PATH/CMAKE_PREFIX_PATH 等 ROS 包发现环境。原预热子进程在模块导入时报告 ResourceNotFound: alicia_flexible_grasp_supervisor，未生成 imports_ready，也未提交新 selection。这里是启动环境问题，不是 GEN61 恢复逻辑拒绝或实物抓取失败。完整录制 `grasp_records/20261022T082125.736672Z_23106e8271e2426c8fea92cfcd1cd961` 的原分类为 interrupted，无实际任务结果，不能改成失败或成功。

原 entry 已退出后，只向该录制 wrapper 的已核 unit/InvocationID 发送 SIGINT，由原处理器结束录制；未发机械臂停止或失能。`actual_attempt_r1/startup_abort_closure_r1/result.json` SHA256 `5f508dce035747c0a6096ddb682905d8be65c8f5f53883a8dfa199de0b1282ea` 核对 bag/log 封口、无打开文件、wrapper/entry/recorder/sampler 均退出。随后新 20 SDK 样本与尝试前姿态一致、无活动任务或动作，恢复手动并收到 GUI 自身 ACK；原 epoch 与 selection4 保持。

补齐与实际节点一致的 ROS 环境后，原 PrewarmedModeRunner 的 imports_ready 握手通过（0.628 秒），刻意不发送选择 release，关闭私有管道后子进程按原逻辑退出75。该 imports-only smoke 不初始化 runner、不执行抓取；已保存完整限定环境键供下一轮采图与入口共同继承。未改原 runner、prewarm、生产源码或硬约束，无需重跑已通过的完整回归。

SanStand 剩约5.0GiB，仅高于录制保底4.5GiB约0.5GiB。按用户既有低于10GiB的维护授权，转由 GPT-6.1-sol / xhigh 审核有限历史清理清单，先保护所有当前恢复依赖、坏帧代表记录和此次中断记录；尚未删除。空间允许后再采新画面进行独立的新尝试，不复用 r1 清场或入口。现场交接/实物成功仍未验证。


## 用户暂停：GEN61 实机交接失败与收尾（2026-10-22）

用户最新指令为“先暂停”。三名 Astra/max 子代理已中断；录制和资源采样 MainPID 均为 0。持续尝试控制已置为 paused、revision=68。本轮结束后的独立现态读取确认 GUI 自身手动确认、任务/路由器空闲、无活动 arm/hand action；暂停收尾没有发送运动或失能命令，也未查询温度。

GEN61 源码与 10,149 项完整回归、三个计算节点部署验收仍保留。实际 scene_start_r9 通过当前图像、远端依赖与原模式入口，selection 4→5；记录 20261022T092802.096230Z_567d85bbe8f54a56af71145548b078f8 已正常封口 failure，原 runner 返回 6，拒绝原因 CONTACT_STATION_HANDOFF_FAILED: CONTACT_STATION_FRESH_FEEDBACK_REQUIRED。不是实物抓取成功。初步冻结证据显示初始与两个到位来源进入融合接触候选；SDK 在失败附近仍有新测量，task 本地反馈快照/锁与交接时效的因果关系尚待确认。三个诊断目录 contact_handoff_diagnosis_r1、contact_handoff_review_r1、contact_handoff_resources_r1 保留，未据此修改生产源码。

第一次 post_idle_r2 因仍非手动被拒绝；随后 manual_restore_r2 因控制参考 epoch 已变化被拒绝，manual_request_sent=false。暂停独立现态读取记录当前 epoch=1792661888995982113、generation=5、manual=true，不复用旧 epoch=1792639534222874592 的运动验收。持续控制 paused68 和新 epoch 都要求恢复时重新建立绑定；不可直接沿用 active67、generation4、旧场景或旧验收。暂停证据：seed_wait_fix_r1/user_pause_r2。

按用户指定 GPT-6.1-sol/xhigh 已完成有限历史清理：仅删除两份已核失败封口 bag，释放 8,304,721,920 分配字节，清理封口时可用约 12.668 GiB，有限清单耗尽后停止；29 文本原件、414 项保护依赖不变，保留完整非图像消息、59 连接定义、首尾视觉与问题方法摘要。完整原 bag 不可恢复。清理回执：maintenance/minimal_trace_cleanup_20261022T083944Z_gen61_history_r1；未上传 GitHub。
