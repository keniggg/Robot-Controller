# SIM-VT-FIXTURE-02 原生规划准入

**NATIVE_PLANNING · PASS，范围为同位姿静止观察。动态执行准入仍为 BLOCKED。** 真实 NativeMoveIt 在 FCL 回归通过之后，对同一固定场景依次运行 `check`、`plan`、`retime`。原 RRTConnect/IPTP 流程返回两个同一关节位置的点，速度、加速度和时间标记均为零；规划与重定时各有 2 次真实密集后验检查。这是一条有效的零位移原生路径。4 s 原伺服保持仍需独立的原物理初态和执行守卫通过。没有生成接近或闭合运动。 [原生静止回执](../plans/native_stationary/results.json) · [原生请求与解](../plans/native_stationary/native/queries.jsonl)

原隔离 worker 对同一新模型和关节/目标位姿做 `audit-only`，实测夹爪开口约 49.999494 mm，控制与关节范围未触发拒绝。原 BIND 支撑接触门收到空接触列表并返回 **`RESEARCH_CARTON_INITIAL_TARGET_SUPPORT_MISSING`**。独立零步进复算得到工作台顶与 carton 底在解析几何上同高，`mj_geomDistance` 给出 +1.734723475976807×10⁻¹⁸ m，实际 `mj_forward` 仍为 0 个接触。冻结无限 Plane 的历史四接触数据适用其自身场景。新有限盒的近零距离不提供原 worker 所要求的实际支撑接触。 [实际拒绝](../models/worker_fixture_preflight/research_carton_initial.json) · [数值复核](../results/worktop_contact_zero_step.json)

停止点位于研究 worker 调用 `research_carton_scene.check_initial`，具体为 `require_stationary_contact`。原接触门、模型、初态和工作台高度均保留。没有以解析近零或 FCL 静止路径替代物理支持证据，没有签发运行释放。后续须为该有限工作台取得原 worker 接受的物理初始化，再按同一契约重绑定执行回执。
