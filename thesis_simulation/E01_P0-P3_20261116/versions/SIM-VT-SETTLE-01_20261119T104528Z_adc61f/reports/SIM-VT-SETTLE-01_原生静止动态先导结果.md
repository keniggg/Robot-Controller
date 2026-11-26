# SIM-VT-SETTLE-01 原生静止动态先导结果

**NATIVE_STATIC_HOLD_PILOT · BLOCKED。** P2 位移守卫终止了独立的重力准备，P3 未进入。因此没有调用 `a_physics_run run`，未发布执行释放、正式试次 ID 或 4 s 伺服保持。正式先导 **0/1**，正式积分 **0 步**，本轮真实积分 **17 步**来自预备阶段。未实施新观察运动、接近、闭合、抬升或搬运。没有启动真实硬件。

**RGBD_CAPTURE、TACTILE_CAPTURE、ONLINE_DELIVERY_READINESS 均为 BLOCKED。** 预备阶段未进入相机和算法进程，新增 RGB-D、渲染、抽象触觉采样和在线交付为 0。原轨迹有真实支撑接触力，原始夹指—目标接触为空。这些标签没有转换成一条新的抽象触觉采集。 [机器执行状态](../runs/status.json)
