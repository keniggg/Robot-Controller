# SIM-VT-SUPPORT-01 动态先导结果

**CARTON_DYNAMIC_PILOT = BLOCKED。** P2 情况 D 和原生 `start_valid=false` 阻断 P3 及 P4，发生 **0/1 次新动态先导、0 个 MuJoCo 积分步**。未启动 `a_physics_run run` 或物理 worker，未写入释放标记、运动轨迹、检查点或 STOP/HOLD 执行结果。没有接近、闭合、抬升或搬运。本轮独立几何程序的一次 `mj_forward` 仅评估封存初态。

沿用原 carton 绑定及静态 RGB-D 存档。原一张静态腕部 RGB-D 通过和无 YOLO 检测锚点仍属上一轮记录。本轮新 RGB-D、渲染、抽象触觉、YOLO 推理和估计器在线交付均为 0。没有新的合法物理源组，没有连接真实硬件。 [执行状态](../runs/status.json)
