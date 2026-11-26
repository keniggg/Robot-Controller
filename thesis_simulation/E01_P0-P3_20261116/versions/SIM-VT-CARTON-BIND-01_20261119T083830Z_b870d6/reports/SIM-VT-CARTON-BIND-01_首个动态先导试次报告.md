# SIM-VT-CARTON-BIND-01 首个动态先导试次

**D · NATIVE_DYNAMIC_PILOT · BLOCKED。** 原生 FCL 拒绝新场景静止候选。原 `a_physics_run run` 未启动，未生成执行释放标记、新动态 run ID 或检查点。零步进 `audit-only` worker 进程保留在模型预检目录。动态先导次数 **0/1**，真实 `mj_step` 次数 **0**。

预登记上限为一轮、4.0 s 仿真、2 ms 间隔、至多 2,000 步和 45 s 墙钟。4 s 对应原稳定性验收的最短时长，45 s 来自 r27 原有限回归；原 5 s 进度看门狗和封口预算由既有执行入口处理。静止分支额外复用原接触分类，在释放前和积分后的原守卫位置禁止意外接触。未到达观察推进、接近、接触、夹指停闭、抬升或搬运动作。没有生成或移植 r27 检查点。 [预算](../configs/pilot_budget.json) · [执行停止状态](../runs/status.json)
