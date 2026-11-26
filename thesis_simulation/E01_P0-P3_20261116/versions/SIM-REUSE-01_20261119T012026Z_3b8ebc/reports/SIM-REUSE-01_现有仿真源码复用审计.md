# SIM-REUSE-01 现有仿真源码复用审计

Ubuntu 上可追溯的原仿真工作树是 `/home/zhuyupei/alicia_wa_full/.worktrees/protocol-v3-upgrade`。已封存的原仿真任务命令、原源码清单和 GitHub 的导出路径三方指向该工作树。初次宿主进程检查未发现正在执行的原 MuJoCo 工作进程或 MoveIt、机械臂驱动进程；结论仅限检查时点，不涵盖后续独立会话或 Windows。

| 工作树 | 分支和当前 HEAD | 工作树证据 |
|---|---|---|
| alicia_wa_full | master · `5900419e7ad1061a854d46d7e7fc95a826926041` | 55 条跟踪状态、51 条未跟踪路径摘要。无 `simulation_validation/a_physics_run.py`。 |
| protocol-v3-upgrade | fix/unknown-motion-timing-20260923 · `6c6c9146b78648c36d3ca6935cbb214023e85b56` | 18 条跟踪状态、136 条未跟踪路径摘要。原仿真源码在此，但整个 `simulation_validation/` 未进入该工作树的 Git HEAD。 |
| carton-segmentation-grasp-gate | feat/carton-segmentation-grasp-gate · `72c1d5f70c9b0af396a34a8c14eb48fcd24414cd` | 本次 Git 状态为空，无相同仿真入口。 |

Git 状态为只读采样，文件身份用逐文件 SHA-256。原仓库 origin 与用户提供的私有源码同步库是两个仓库。工作树当前 HEAD 无法独自标识仿真实际源码。[Git 状态与源码汇总](../audit/source_identity_and_milestones.json)

## GitHub 快照与当前文件差异

私有库两次提交分别为 11 月 12 日 00:32:13 及 11 月 14 日 20:54:58，均为美国太平洋时间。通过 GitHub 读取提交和两次源码清单的 blob 身份，与本机历史上传回读清单的 Git 对象与 SHA-256 核验一致。另直接查询 27 个重点路径的对象身份及缺项，核对优先级源码、历史诊断原件和生产驱动引用。两次快照均为源码导出，未包含可直接运行的依赖环境、录制或权重。 [11 月 12 日快照](https://github.com/keniggg/Robot-Controller-Source-20261112/commit/08ccc7bf9a35e47e2160f591876da32709a301f4) · [11 月 14 日增量](https://github.com/keniggg/Robot-Controller-Source-20261112/commit/e56551aedf0509160abf646f964e7086b525f543) · [实时 GitHub 只读回执](../audit/github_live_readback.json)

| 核验范围 | 身份对比 |
|---|---|
| 11 月 12 日 → 11 月 14 日（两树归档路径） | 136,543 份相同、26 份内容变化、757 份新增。 |
| 同两次提交的 `simulation_validation/` | 400 份相同、26 份内容变化、54 份新增。 |
| 11 月 14 日归档 → 当前本地同路径 | 137,326 个声明路径中 137,323 个字节及 Git 文件类型/权限一致，3 个内容变化。归档未收录的本地新增文件不计入分母。 |
| 11 月 14 日 `simulation_validation/` → 本地同路径 | 480 份中 477 份一致。3 处变化为 `a_physics_run.py`、`a_physics_worker.py`、`production_sensor_graph.py`。独立候选另新增 `prepare_delivery_candidate.py`，为快照之后的代码。 |

11 月 12 日与 14 日之间，下列核心模块的 Git blob 一致：`a_dynamic_model.py`、`a_model_semantics.py`、`native_moveit.py`、`experiment_runner.py`、`trajectory_component.py`、`closure_phase.py`、`tools/mujoco_digital_twin_server.py`。物理入口、物理 worker、虚拟执行和诊断阶段代码在两次同步之间有变动。表包含源文件级差异和当前 SHA-256。[核心源码逐文件比较](../audit/github_core_source_comparison.csv) · [全部差异路径](../audit/github_snapshot_worktree_differences.csv)

现地三个变更文件与新的同路径候选文件符合本地 source1621 清单。候选加入 `--prepare-delivery-candidate`，仅用于已限定资格的隔离虚拟执行和仿真时钟路径。审计时可追溯的 r1622 结果在 pytest 收集期因系统 `Function` 缺少 `path` 属性结束，零物理步、无新测试通过证据。该诊断仅说明该次收集失败，功能效果和后续运行需依各自回执独立判断。[source1621 变化与 r1622 回执](../audit/post_snapshot_candidate_source1621.json)

## 两次历史完整任务的对照

| 项目 | 已验收 1583 / source1562 / 审核 1589 | 失败 1599 / source1592 / 审核 1600 |
|---|---|---|
| 物理推进 | 124,324 步、248.648 s 仿真、952.466 s 物理阶段墙钟 | 48,701 步、97.402 s 仿真、404.942 s 物理阶段墙钟 |
| 结果 | 5 段动作成功。补视、再感知、重规划、接近、下降及双侧受力闭合经原 30 项物理检查。到位取证弃 30 条，32 项总取证未通过。 | 3 段动作成功。第 4 段预抓取准备还未被接受，driver PREPARE 拒绝 `REFERENCE_PREPARE_NOT_STATIONARY`，没有下降或闭合。 |
| 模型与轨迹 | A MJCF 2f7b9f6f… | A MJCF 2f7b9f6f…，与 1583 逐字节相同。 |
| 提升、真机、实时 | 无抬升验收、无硬件验收、实时性能待验收 | 同一限制，未运行后续阶段。 |

两个实际运行的命令、计划、模型、轨迹均核验 SHA-256。source1562 到 source1592 的**规范源码映射**仅变化一份 `planning_diagnostics.py` 并新增 `support_diagnostic_codec.py`。不同的诊断编码与交接发生时间可能有关，现有 A/B 证据不能单因归因。1599 已保存的真实顺序是一次相同 SDK 保持词提交更新，端点仍持有旧交付戳，随即 `pending_complete=false` 触发 PREPARE 拒绝；动作、空间与计算预算耗尽缺乏证据。组件 1608 用构造顺序验证 16 项原 C++ 端点行为，零物理步，未应用修复。[GitHub 历史验收追溯](https://github.com/keniggg/Robot-Controller-Source-20261112/blob/e56551aedf0509160abf646f964e7086b525f543/provenance/VALIDATION_STATUS.json) · [本地历史归档指纹](../audit/source_identity_and_milestones.json)

对新的研究复用，应在独立副本中使用按 source1562 清单校验的原文件。GitHub Nov14 中运行器、worker 与生产图仿真接线的原字节符合 source1562，同期的诊断源码原件位于 `provenance/accepted_completion_r1562/source_overrides/simulation_validation/planning_diagnostics.py`。这保留 1583 的历史可追溯性，同时保留 1599 和 r1622 的独立失败记录。[历史源码字节回读](../audit/post_snapshot_candidate_source1621.json)
