# A 模型检查与 Windows 显示状态（2026-11-04）

本文件记录此前静态检查。用户后续已授权独立A动态副本并完成一次真实物理基线，结果为第3步越限停止；参见 [A_PHYSICS_EXPERIMENT.md](A_PHYSICS_EXPERIMENT.md)。原静态包及本页数值原样保留为来源证据。

用户确认实机相机外壳与安装板对应 A：生产 URDF / v5.5。Ubuntu 已发布该模型的静态检查会话，**尚未启动 A 的物理步进或完整未知物体抓取**。Windows 原生窗口是否实际打开需要 Windows 端确认，HTTP 可访问不能代替该验收。

后续 Ubuntu 重启导致下文 r2 临时服务消失，已恢复为 r3 服务，保留同一静态会话和包；当前启动/停止命令与日志见 [DISPLAY_RECOVERY.md](DISPLAY_RECOVERY.md)。下文 r2 服务信息是首次发布时的记录。

## 当前显示

- 地址：`http://192.168.26.129:8766/`，保留 `/health.json`、`/manifest.json`、`/state.json`、`/viewer.zip` 四个只读 GET；没有控制接口。
- run_id：`mujoco-52e0885f9ada4c02bc3637370d7edf99`。
- 模型 SHA256：`cc2cf099ce36a5e02f6e8d43939f3cb8a1d61c92cf8c9cfba7a7007994ea0c3f`。
- viewer.zip SHA256：`930af8c6713eb164214e201c8d80462fab226411075bedf938a665fa8e445ed2`。
- schema=1，MuJoCo=3.2.3；`mode=static_model_inspection`、`physics_active=false`，查看器显示 `STATIC A model inspection / no physics or grasp`。
- 本会话只有一帧实际 `mj_forward` / `mj_getState` 结果，`real_mj_step_calls=0`。sequence=0、cycle=0、simulation_time_sec=0，phase=`A_CAD_static_inspection_no_grasp`。不会伪造递增序列或心跳来冒充物理运动。
- 连续 HTTP 采样 12 次、5.526 秒，上述状态均不变；模型、ZIP、HTTP/包内 manifest、frames.json、state.json 身份一致，manifest 按字节稳定。这是静态发布验收，不是实时仿真验收。
- 新会话需要桥接器下载新包；旧 B 包不适用。`http://192.168.26.129:8766/` 是服务状态页，三维窗口仍由 Windows 原生查看器打开。

服务：`simulation-static-A-display-20261104-r2.service`。没有固定失效时间；保持运行至操作员停止、进程故障或 SSD 身份检查失败。旧 B 的失败物理参考及旧发布描述完整保留。

## 检查结果及范围

实验根：`/home/zhuyupei/ssd_data/实验记录/Robot-Controller/maintenance/simulation_cad_a_20261104_r1`。

| 检查 | 实际结果 | 尚不证明 |
|---|---|---|
| 原 CAD 身份 | 生产 `Grasp_base.STL` 与原 v5.5 同 SHA256；用户选择 A 已登记 | 动力学、光学和执行标定全部合格 |
| A 完整模型静态运动学 | 26 个关节姿态，位置最大差 0.957 µm，旋转矩阵最大元素差 2.742e-6；0 次 mj_step | 运动路径、接触或抓取成功 |
| A 虚拟相机 | 画面可见物体与支撑面；120 个像素射线深度误差 p95=9.077e-8 m | 光心附近遮挡已解决 |
| 光心附近 CAD | 120 条射线仍在近裁剪距离内遇到本机 CAD，轴向距离 5.712–10.776 mm | 这些表面一定是可透光镜片 |
| A 夹指开口 | 每指位移 25 mm 对应约 49.9996 mm 几何间隙；单关节数值不能直接当总开口 | 实机开口有 100 mm、驱动映射已标定 |
| 查看器装载 | Ubuntu 隔离环境加载当前包、恢复真实记录状态通过；0 次 mj_step | Windows 4070 渲染或显示帧率已验收 |
| 定向契约测试 | 最终 25 项 Mock 测试通过，0.10 秒；隔离器墙钟 1.072 秒 | 物理试验或完整生产回归通过 |

相机检查中的数值深度对齐通过，但 `optical_origin_occlusion_unresolved=true`，总体 `optical_sensor_accepted=false`。独立三角面连通性检查找到外壳与薄面板交点；仅凭 STL 无法证明光学透射语义。没有移动光心、隐藏几何或修改手眼来放行。

原 A/B 的夹指坐标方向、零位、部分关节限位与惯量定义不同，不能直接沿用 B 的控制映射。报告中的机器人总质量还包含不同的固定基座定义，不能直接当作运动质量比值。未修改任一原始物理参数或生产模型。

`confirmed_robot_geometry.json` 绑定 A 的实际网格 SHA256，并标记 `unknown_object_physics_ready=false`；`regular_box_scenarios.prepare_generated_context` 和 `unknown_sensor_suite` 在创建新 B 场景之前拒绝执行。旧 B 历史参考入口仍保留其原身份与失败结果。

本轮步进数为零，物理步 p50/p95 和 physics-only RTF 均不适用；没有将 HTTP 或 Windows 显示频率当作物理性能。

## 源码与可复现命令

源码只位于 `simulation_validation/`：`cad_a_inspection.py`、`static_display_capture.py`、`confirmed_robot_geometry.json`、`regular_box_scenarios.py`、`unknown_sensor_suite.py`，以及现有只读发布/查看器模块。运行记录保存在 SSD，生产源码与部署不变。

```bash
cd /home/zhuyupei/alicia_wa_full/.worktrees/protocol-v3-upgrade
cad_records='/home/zhuyupei/ssd_data/实验记录/Robot-Controller/maintenance/simulation_cad_a_20261104_r1'

# 只输出当前计划；预期 selected_geometry=A、runnable=false，不建输出目录。
python3 -B -m simulation_validation.unknown_sensor_suite \
  --output "$cad_records/unknown_sensor_new" \
  --source-manifest "$cad_records/source_manifest_r4.json" --count 9 --seed 20261104

# 重现静态检查。新输出路径必须不存在；来源变化后需另行冻结。
python3 -B -m simulation_validation.isolation run \
  --output "$cad_records/static_inspection_new" \
  --source-manifest "$cad_records/source_manifest_r4.json" --cpus 4,6 --timeout-sec 90 -- \
  -m simulation_validation.cad_a_inspection inspect \
  --reference-run '/home/zhuyupei/ssd_data/实验记录/Robot-Controller/maintenance/simulation_regular_boxes_20261104_r1/sensor_pilot_r1'
```

每次新实验必须新建 run_id，不得把上述显示会话改成动态物理会话。完整执行参数与输出以各实验目录 `command.json`、`stdout.log`、`isolation_result.json` 为准。失败的首次显示启动参数顺序、隔离内宿主计划测试等记录保留，不能把测试框架问题写成物理抓取失败。

停止当前显示服务：

```bash
systemctl --user stop simulation-static-A-display-20261104-r2.service
```

如已停止，以下命令仅恢复当前已发布静态会话的只读服务；输出目录须是新的，端口须空闲：

```bash
cd /home/zhuyupei/alicia_wa_full/.worktrees/protocol-v3-upgrade
display_root='/home/zhuyupei/ssd_data/实验记录/Robot-Controller/maintenance/simulation_automation_20261104_r1'
python3 -B -m simulation_validation.display_service run \
  --output "$display_root/display_service_static_A_new" \
  --publication-root "$display_root" --publication-pointer "$display_root/serving/current.json" \
  --listen 192.168.26.129 --port 8766
```

当前服务日志：`simulation_automation_20261104_r1/display_service_static_A_r2/stdout.log`；启动日志：`static_A_display_r1/display_supervisor_r2.log`。当前包：`static_A_display_r1/package_r2/viewer.zip`。前台恢复命令可用 Ctrl+C 停止。

## 未完成

先解决 A 的光学外壳契约和 50 mm 夹指坐标转换，再独立验收未知感知、补视与抓取可达性、隔离 MoveIt / 原任务状态机以及接近和夹持。场景里的物体真值仍不能传给算法；抬升仍不在当前场景范围内。Windows 实际窗口显示待客户端反馈。没有连接真机、相机、ROS 或生产预测服务，没有部署或上传 GitHub。
