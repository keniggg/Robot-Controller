# 历史补视轨迹的隔离物理验证（2026-11-06）

实验根：`/home/zhuyupei/ssd_data/实验记录/Robot-Controller/maintenance/simulation_supplement_history_20261106T090923Z`。
源码入口：[historical_observation_component.py](historical_observation_component.py)，仍由原 [a_physics_run.py](a_physics_run.py) 启动、[a_physics_worker.py](a_physics_worker.py) 步进与记录。

本轮优先使用真实补视失败记录。SSD 的 11 份历史失败清单与首次失败证据见实验根 `history_reference_index.json`。SanStand 的 gen8 直接夹持参考已从只读压缩库按原路径、分块及完整 SHA256 恢复到新证据目录；用户确认“已夹住新目标”，程序原结果仍为 unknown / GRASP_HOLD_UNVERIFIED，无抬升。不能把它改写为自动验收成功。

补视轨迹来自真实记录 `20261104T024601.296446Z_8d6672c5665c4ce7bc946ad909ece3b3`。GoalID 为 `/motion_gateway-2-1793760404.007`，32 个点，原动作 34.808972673 秒，原 action status=3/error_code=0。后续近场派发被 PHYSICAL_ACTION_START_OR_DEADLINE_INVALID 拒绝，整轮仍失败。本次保留 goal 原字节和全部原始时戳，不恢复旧计划执行权。

## 新实验的边界与结果

- 物体是原有合成规则盒体，初始关节姿态来自上述真实指令。不是重建历史实物；世界真值只给场景生成及独立评估器。
- 9 个不同摆放的预检中 2 个合格，7 个因完整投影不满足 10% 边缘余量被拒绝，均保留。不是 9 次抓取。
- 两个合格摆放分别启动原生产感知/规划图和真实 MuJoCo。第一个停在 `no_center_instance`，第二个产生 14 个初始视角接触候选后被 `A_DYNAMIC_TWIN_GATE_UNIMPLEMENTED` 阻止。未强迫补视；原门控未放宽。
- 独立补视运动组件复用原 Noetic 样条、原控制器重定时、连续速度/几何检查和原有受限伺服。当前 Joint3 等关节速度限制使派生轨迹变为 66.137114447 秒；原路径不变，归一化多项式最大差约 2.63e-10。加前后各 4 秒稳定检查，共 74.138 秒。原轨迹单独保存。
- 第一次物理运动在 64.430 秒、32,215 步因原墙钟预算停止；Ubuntu 5 Hz 诊断渲染累计 68.514 秒，完整终点未到达。
- 明确无算法消费图像的对照中，仅把 Ubuntu 诊断渲染改为 1 Hz。Windows 按收到的真实状态独立实时渲染，不受此采样率限制。第二次完成 37,069 个真实 mj_step，74.138 秒仿真，物理循环墙钟 74.418 秒，运动组件通过。两轮共同前缀 32,215 个积分状态逐值相同。
- 最终关节最大误差 0.0145232 rad，末端 FK 位置误差 6.2007 mm、方向误差约 1.18655°；速度约 1.09e-13 rad/s。夹指 mimic 最大残差 0.155335 mm。它们是模型测量，不是硬件标定结果。
- 186 个沿途物理状态的独立投影检查全部满足完整入镜及 10% 余量；这不是完整逐像素遮挡证明，也不是原实物视野复现。

**完整自主补视抓取仍未通过，完整任务试验数仍为 0，抓取成功率为 null。** 历史已计划轨迹的物理跟踪不能替代本轮补视决策、实际到达测量、注册融合、接触与夹持链。

## 验证与性能

r56 的来源、样条与预算契约测试 34 passed；增加诊断采样隔离后 r57 的相关检查 41 passed（2.44 秒，4 条既有 Noetic DeprecationWarning）。这些是构造输入测试，不是物理轮次。

真实 r57：step p50/p95=73.417/151.858 µs；累计 mj_step=3.063602 秒，physics-only RTF=24.1996；控制器 4.305616 秒，观测 10.000224 秒，序列化 6.268342 秒，发布 IO 12.430208 秒，主动等待 14.154090 秒。75 次 Ubuntu 诊断图渲染 13.848992 秒。计时范围分开，Windows FPS 不计入物理性能。

首个离线分析命令误从全局环境导入 MuJoCo，产生 ModuleNotFoundError；保留 `observation_analysis_r57/`。改用现有隔离依赖加载器后 `observation_analysis_r57b/` 成功，没有重跑物理。每个实验都保留原结果、事件、逐步轨迹和冻结配置。

## 启动与停止

默认入口只打印计划。`observation_physics_launch_r57.json` 保存完整实际 argv；再次启动必须用新输出目录、核验当前源码并冻结新 source manifest，不能覆盖本轮。核心参数如下，其余经核验的 A 包/相机/SSD 发布参数见该 argv：

```text
python3 -B -s -m simulation_validation.a_physics_run run
  --trajectory-component <本实验根>/prepared_historical_observation_r56/results.json
  --initial-scene <本实验根>/historical_pose_catalog_r55/centered_004/results.json
  --rounds 1 --round-sim-sec 74.138 --max-wall-sec 120
  --profile mimic_adjacent_implicit --opening-m 0.045 --qualify-stability
  --telemetry-rgbd --diagnostic-rgbd-hz 1
```

诊断采样参数与 production graph 同时出现会拒绝运行；生产传感采样仍从冻结 `/camera/publish_fps` 读取。前台 Ctrl+C 或对本次外层启动 PID 发送 SIGTERM 正常封口，只停止本次隔离进程。只读显示服务独立保留：

```bash
systemctl --user stop simulation-A-display-20261105-r5.service
```

上述物理轮次均已结束，HTTP 末态必须保持 `finished_mj_step`，不能改成实时。未连接硬件、相机、ROS master 或生产预测服务，未修改生产代码/部署，未上传 GitHub。
