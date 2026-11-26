# SIM-REUSE-01 有限仿真复用验证结果

**原有 A 模型闭合组件复用通过。** 在 SSD 独立副本用原 `simulation_validation.a_physics_run` 完成一次有界真实 MuJoCo 运行。入口、物理 worker 和涉及源码按 source1562 逐字节绑定。本次复验的工况是历史已通过的 r27 固定闭合组件，使用其原检查点、几何通过回执、原场景与相机配置、单轮 8 s 仿真范围、45 s 总墙钟预算。输出使用独立 SSD 配置，模型、限位、碰撞及停止守卫均沿用原实现。

## 实际证据

|项|本次结果|
|---|---|
|只读 plan|原入口生成计划。source1562 对应源文件绑定，公告指针仅落到本目录 private_publication。|
|模型与指令读取|调用原 a_physics_worker 的 audit-only。 MuJoCo 3.2.3 A 过程模型 nq/nv/nu=15/14/8，真实步进 0，初始控制量在范围之内。已读取 source_fixed_close_component 的原几何证明和物理检查点。|
|MoveIt/FCL|单独调用原 native_core_probe 完成 7 项，含实际构型合法、FK 到 KDL IK、OMPL 轨迹、障碍碰撞拒绝、不可达拒绝、超过 50 mm 拒绝及场景接口摘要变化。该阶段无物理推进。|
|原执行与反馈|4,000 行对应 4,000 次真实 mj_step，2 ms 采样，仿真 8.000 s。每步有 8 个目标、关节位置和速度。初始化后无 qpos 写入或限位/数值终止。|
|接触|首次接触 1.390 s，首次双侧相对接触 1.396 s。原闭合终点左右法向力分别 0.1340、0.1352 N，仅作模拟物理评估。四个接触事件与历史 r27 数值完全复现，抬升和抓取成功为未评估。|
|RGB-D|原相机按约 5 Hz 原仿真时钟采帧，保存 41 组 653×489 理想 RGB-D、原始深度及采集时间。渲染器为 llvmpipe (LLVM 12.0.0, 256 bits)。本轮未向原任务感知图或论文策略发送视觉估计。|
|停止与取消|原 C++ 双参考端点和 GoalID 精确取消、Noetic 轨迹采样及STOP限速的软件测试 3/3 通过。首次测试因副本遗漏原 C++ 头文件，1 项编译失败、2 项通过。复制冻结头文件后复验通过，保留两次日志。动态停止延迟、停止距离和 HOLD 漂移尚未实测。|
|安全和来源|原 bwrap 私有设备与网络命名空间、只读主机挂载和 seccomp 均有回执。网络边界尝试 0，硬件连接 0，研究控制派发 0。|

原命令为 `python3 -B -s -m simulation_validation.a_physics_run plan|run ...`。确切参数和工作目录保存在 logs，模型与 FCL 预检先于真实单轮运行。留存原 `viewer.zip` 和采集图。该包随原入口携带初始状态，完整动态轨迹与终态另存，Windows 未启动。截图来自 Ubuntu 原渲染文件。

[本次入口命令](../logs/fixed_close_command.json) · [物理结果](../native_runs/fixed_close/physics/round_00/results.json) · [原隔离器回执](../native_runs/fixed_close/physics/isolation_result.json) · [原 MoveIt/FCL 结果](../native_runs/native_moveit/results.json) · [STOP 用例回执](../audit/stop_contract.json) · [截图清单](../figures/sim_reuse01_figure_manifest.json)

## 腕部图像与停止接口的适用范围

41 张腕部彩色 JPEG 中 40 张字节相同，并且全部图像相对首帧的最大解码通道变化为 1 个灰度级。人工查看留存截图未识别出独立目标。深度像素有效率为 100%，仍无法据此确认目标可见。该工况验证了原相机渲染、采帧和时间戳链。RGB-D 产物用于记录当前观测局限，视觉部署能力待单独验证。

源码检查确认 `VirtualExecution._stop()` 仅安装机械臂停止曲线。夹指 `gripper_curve` 仍由 `next_command()` 独立推进，精确 GoalID 取消也调用同一臂停止函数。原软件用例因此只支持机械臂停止及动作取消复用。夹指 `STOP_CLOSING` 的专用执行映射维持 HOLD。 [适用范围核查](../audit/reuse_limits.json)
