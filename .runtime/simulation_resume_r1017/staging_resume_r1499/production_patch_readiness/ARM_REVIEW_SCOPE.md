1511 的 `actual_arm_lifecycle_handoff` 在 `any(None)` 处报错。独立只读核查确认，这是审核代码把组件专用遥测应用到完整 graph 路径的问题。`None` 本身不表示零命令、没有命令或机器人静止；graph 运动时该字段也可以是 None。原 1511 失败回执保持原样，此文不替代新的完整复核结果。

实际来源：

- [a_physics_worker.py](/home/zhuyupei/alicia_wa_full/.worktrees/protocol-v3-upgrade/simulation_validation/a_physics_worker.py:351) 仅由 `main_motion_speed_component`、`trajectory_component`、`motion_stage` 创建 component；本次配置三个字段均明确为 null，`production_graph_config` 有绑定，`virtual_execution=true`。第 754 行仅从 component 读取 `commanded_velocity_rad_s`，没有读取 graph 的 `execution.command_velocity`。
- 完整路径是 worker → GraphProcess → ProductionSensorGraph → VirtualExecution，返回位置命令并在实际写 ctrl 后提交。`VirtualExecution.commit_written` 在锁内验证 issued target 与 actual 8 轴 ctrl 精确相同，然后调用 ARM barrier；只有通过 `_stationary` 的 8 轴有限/严格零速度、已写位置、量化位置与 7 个 SDK 字的精确比较，才能记录 suppressed。其 `pending.motion` 必须 false，pending step/stamp 也必须正确。见 [virtual_execution.py](/home/zhuyupei/alicia_wa_full/.worktrees/protocol-v3-upgrade/simulation_validation/virtual_execution.py:565) 和 [arm_write_barrier_candidate.py](/home/zhuyupei/alicia_wa_full/.worktrees/protocol-v3-upgrade/simulation_validation/arm_write_barrier_candidate.py:135)。
- 000001 ARM 记录唯一 suppressed step 为 44521，retained stamp 为 1794648980563937824。真实 SDK commit 第 2938 行（step 44471）具有相同 stamp，`motion_intent=false`、7 个 SDK 字与 ARM retained words 完全相同，其 8 轴 positions 与 trace 44520/44521/44522 的 ctrl 完全相同。此后到 suppressed step 没有另一个实际 commit；下一 commit 为第 2940 行、step 44531。三步测得关节速度最大绝对值约 5.35e-14，这是辅助观测，不代替零命令证明。逐文件、逐行 SHA 及实际字段见 [ARM_REVIEW_SCOPE.json](/home/zhuyupei/alicia_wa_full/.worktrees/protocol-v3-upgrade/.runtime/simulation_resume_r1017/staging_resume_r1499/production_patch_readiness/ARM_REVIEW_SCOPE.json)。

建议新只读审核使用明确的 graph 遥测分支，判定条件同时成立才可把 None 标为“不适用”：

1. key 必须实际存在；三种 component 配置必须明确为 null，实际 graph 配置、virtual execution、物理时钟、模型和 run_id 绑定一致。worker、graph 两级、virtual execution、ARM barrier、SDK codec/feedback 源码及实际配置全部与本轮来源记录匹配。不能凭字段为 None 反推运行模式。
2. 原 ARM 的来源、启动授权、deadline、lifecycle、action 原字节、native predicates、未重试、统计计数、suppressed step 唯一性等条件继续成立。None 分支不替代这些检查；不能以历史 fixture 或 `passed=true` 单字段代替实际记录链。
3. suppressed step 必须有同 run/model/cycle 的连续 step-1 和 step 的真实物理记录；8 轴 ctrl 每项为非 bool 的有限数，长度正确，值精确相等。缺前驱、重复步、跳步、错误 run/model、NaN/Inf 或任意轴变化均拒绝。后继相等是本次额外旁证，不应以未来是否开始合法运动决定此时抑制是否正确。
4. 用唯一 retained SDK commit 绑定本次 `retained_write_stamp_ns`，验证其 positions 等于这份实际 ctrl、SDK words 等于 ARM retained words、`motion_intent=false`、确实先于 suppressed step，并排除其后至 suppressed step 的任何新 commit。对应原 barrier 代码必须仍执行严格零 command velocity 与相同 SDK 字的判定；不能从物理位置没变或小 qvel 推测零命令。
5. 对非 null 的速度字段也保留严格校验。此次只读 graph 审核可明确要求其为 null；若审核器要支持 component 模式，应另行绑定 component 类型和维数，要求有限的明确零向量，不把未知路径或 null 自动当成零。禁止 `value or []`，它会把缺失、空容器及其他假值混作成功。

建议有限验证集：一个本次真实 graph 正例及同类型、独立命名的轻量 JSON 负例，所有变体只在临时测试输入内创建，不改原件。

- None 与字段缺失；null 但 component 存在；null 但 graph/virtual execution/源码或配置绑定不成立。
- 空向量、错误维数、bool、字符串、非有限数和非零速度，均不能作为零速度通过。
- 前驱缺失、步不连续/重复、run/model/cycle 错配；ctrl 某一轴改变；前后 ctrl 同时被改但与 retained receipt 不符。
- retained receipt 缺失/重复、错误 stamp/step、motion_intent=true、SDK 字长度或值改变、positions 改变；suppressed step 出现实发 commit 或区间内新增 commit。
- 原 ARM lifecycle/source/action/deadline 任一条件失败，None 分支也必须拒绝。

以上只修正审核证据的适用范围，不改物理过程、worker、速度上限、ARM 实现或任何旧结果；是否全部验收通过仍由新的独立只读复核给出。
