# SIM-E04-B-GRIP-01 失败与局限

|试次|阶段结论|真实 MuJoCo 步|执行原因或未执行原因|
|---|---|---:|---|
|G0|PASS|4000|在线影子|
|G1|PASS|4000|predeclared_contact_free_interface_trial|
|G2|PASS|4000|R0_E04_STOP_CLOSING|
|G3|PASS|4000|R0_E04_STOP_CLOSING|
|G4|PASS|4000|supervisory_tactile_expired|

保留正向闭合与停闭实验各自的结果语义。G3 和 G4 是仿真假设的交付条件。启动期缺触觉时只能等待原闭合是否实际活跃再判断是否需要中断。G4 若因过期停止，执行端的监督锁存独立于 E04 的拒绝新运动。观测恢复不刷新旧样本时间，也不会恢复已中断的旧曲线。

腕部 RGB-D 仅用于原相机记录。本场景无通过验证的物体定位输出。外部截图是按实测仿真状态静态重绘的展示视角。样件为 r27 原组件盒体。真实电子皮肤标定状态、P0 全场景安全许可和正式研究对照保持原边界。本轮的时间与位移只对实际冻结模型、阈值和工况有效。抬升、稳定抓持、滑移和新物体泛化未评估。

[各试次原保护与评价](../evaluation/acceptance.json) · [冻结配置](../configs/protocol.json)
