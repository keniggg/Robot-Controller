# 未知物体仿真与生产隔离

最新进度与用户要求的全任务成功率/完成率验收定义见 [A_STABILITY_AND_GENERALIZATION.md](A_STABILITY_AND_GENERALIZATION.md)。后续独立A持位已经运行，但完整未知物体闭环仍未接通，不能沿用旧B构造器或以持位通过代替任务成功。

后续独立 A 动力学组件基线已实际执行，详见 [A_PHYSICS_EXPERIMENT.md](A_PHYSICS_EXPERIMENT.md)。该基线未运行未知感知/补视/任务状态机，且在第3个物理步越限停止，因此不改变本页未知物体闭环未通过的结论或现有输入保护。

本入口只属于 `simulation_validation`，不能进入真机的源码、部署、启动配置或运行环境。世界生成器设置物体；机械臂算法仍面对未知物体。生产算法只读导入，不修改安全门控。

当前实际进度是虚拟相机输入预检。完整未知感知、补视、MoveIt、原任务状态机、接近和夹持链路尚未接通验收。已有参考物理演示、Mock 测试和传感器采集都不代表完成抓取。

最新状态：用户已确认左侧 A（生产 URDF / v5.5）与实机一致。已完成 A 的静态运动学、相机和夹指坐标检查，并在原 Windows 服务地址发布新的 **静态** A 会话；新增 `mj_step=0`。相机光心与外壳的光学关系、50 mm 开口坐标转换仍未验收，因此新未知物体入口明确阻止回退到旧 B 模型。当前运行信息、实际输出及未通过项见 [A_MODEL_INSPECTION.md](A_MODEL_INSPECTION.md)。下文的 B 批次与旧命令是历史结果，不代表当前已启动抓取。

## 输入边界

| 参与者 | 可以读取 | 不作为算法输入 |
|---|---|---|
| 私有世界生成器、MuJoCo、事后评估 | 物体形状、尺寸、材料、世界位姿、CAD | 此处真值只供物理计算及独立评估 |
| 未知物体算法 | RGB-D、相机内外参、虚拟关节反馈、仿真时戳 | 真值尺寸/位姿、目标 ID 掩码、隐藏表面、预计算抓取 |
| Windows 查看器 | 场景及真实记录的物理状态 | 不生成物理反馈，不向算法提供物体真值，不控制任务 |

`unknown_packet.py` 对字段和数组使用白名单并核对 SHA256。`unknown_consumer.py` 仅是原生产感知组件的独立接线，还未运行本轮被拒绝的输入；不能把该文件的存在记为完整感知或任务通过。感知输入检查通过后，仍须单独验证感知调用、原流程状态交接和虚拟传输。

40 mm 是世界抽样限制，不向算法传入物体宽度。真实夹爪模型仍为 50 mm，原余量不变。当前基准物为假设的 80×40×30 mm 不透明长方体，三组稳定放置面及随机平面位姿，种子 `20261104`，共 9 个待筛选场景。这不是对用户实物尺寸的测量。桌面采用无限物理平面，不进行抬升验收。

这些场景的补视及抓取可达性 **尚未确认**，只有通过原规划检查后才能列入用户要求的可达场景。不能把抽样坐标范围当作可达性证明。

## 本次实际结果

实验根目录：`/home/zhuyupei/ssd_data/实验记录/Robot-Controller/maintenance/simulation_regular_boxes_20261104_r1`。

- `contracts_r2`：28 项 Mock/输入契约测试通过，0.36 秒。
- `contracts_r3`：新增 8 项 Mock/解析几何测试通过，0.26 秒。两组不是完整生产回归，也不是物理抓取测试。
- `model_comparison_r1`：34 组关节位置的完整 CAD 运动学对照，新增 `mj_step=0`。TCP 固定变换后最大位置差约 8.13 µm；关节限位存在原始差异，未修改。此项不证明动力学/相机模型已校准。
- `camera_mesh_audit_r2`：在已有真实末状态上独立三角面求交和原模型渲染，新增 `mj_step=0`；Link6 占画面约 52%。中心射线在前方 6.586 mm 进入网格、30.430 mm 离开网格，渲染中心深度 30.430 mm。原近裁剪平面约 19.361 mm，首个交点被裁剪。
- `unknown_sensor_batch_r1`：计划 9 个场景，首个实际执行 100 次 `mj_step`、0.2 秒仿真后，输入检查拒绝；随后停止，其余 8 个场景未执行。没有启动未知感知、补视、抓取或抬升。

此次会话 `mujoco-5e6f29942280440a83af704de03db5d0`，模型 SHA256 `0f2dce317509ce651b8d3d2101b75aa21c0d7ed7ae9683528b57115ac638c5d7`。结果分类为 `virtual_camera_input_rejected`，不是抓取失败。

首个场景原始逐步轨迹、真实参考帧和稳定 manifest 位于 `unknown_sensor_batch_r1/box_00/sensor/`。各轮及批次都有 `results.json`、`events.jsonl`、`analysis_summary.md`；轨迹是 `sensor/trajectory.jsonl`。记录保存原始深度、RGB 和被拒绝的传感器包供诊断，未交给算法。

原相机位姿与保留的历史 TF 约差 22 µm / 0.00444°，但与当前 MuJoCo CAD 存在上述遮挡矛盾。已定位到传感器/CAD 兼容性环节；尚不能认定是旧相机外壳模型、安装模型还是光心定义造成。需要核对相机安装和光学开口证据，不能随意移动光心、隐藏 Link6、改手眼或放宽输入检查来取得通过。

用户随后明确“确认与原 CAD 一致”。据此继续只读核对，发现项目里存在两套不同的原始 CAD：生产 URDF 的 `Grasp_base.STL` 与 `Alicia_D_v5_5/Grasp_base.STL` SHA256 完全一致；本轮 MuJoCo 使用 `Alicia_D_v5_6/gripper_50mm/Link6.STL`。原始 STL 独立求交显示前者中心光轴出射距离约 7.635 mm，后者约 30.434 mm，两个局部相机坐标只有约 0.199 mm / 0.000711° 的差异。不能用这个很小的坐标差解释约 23 mm 的表面差异。

已有 `finger_cad_separation.py` 只对夹指的两套 CAD 联合包络作证明，不能据此推导夹爪座和相机一致。`camera_frame_comparison_r1` 和 `cad_comparison_figure_r2` 均是只读诊断，新增物理步数为 0，没有更换任何物理模型。对照图左 A 为生产 v5.5 夹爪座，右 B 为当前 MuJoCo v5.6/50 mm 夹爪座；需要将用户所说的原 CAD 绑定到具体版本，不能仅凭夹爪开口名称选择整机版本。

原始网格对照图：`cad_comparison_figure_r2/cad_optical_comparison.png`。它没有修改三角面，不是物理实验画面或未知感知结果。原图生成 r1 因本机旧 Matplotlib 缺少 `set_box_aspect` 退出；r2 仅改用相同坐标轴范围后正常生成，不改模型数据。

诊断 r1 的只读状态检查曾因 `mj_forward` 更新求解缓存而退出。r2 在重建渲染变换后恢复原积分状态，再验证逐值不变；两次记录保留。此诊断问题不改写成物理抓取失败。

## 性能范围

本次首个场景只包含静止参考控制及物体自然沉降，不代表运动/接触任务性能。

| 项目 | 实测 |
|---|---:|
| 真实物理步 | 100 |
| 步耗时 p50 / p95 | 24.192 / 32.375 µs |
| physics-only RTF | 78.367 |
| 原控制器调用 | 4.558 ms |
| 状态 JSON 序列化 | 4.757 ms |
| 状态发布/轨迹 IO | 4.664 ms |
| 故意节拍等待 | 0 ms |
| RGB 与深度渲染 | 513.090 ms |
| 传感器序列化及图像 IO | 28.388 ms |

RTF 分母仅为 `mj_step` 调用耗时；渲染由 Ubuntu llvmpipe 软件执行。本轮没有测量 Windows 4070 显示帧率。worker 总墙钟 5.66 秒、CPU 123%、峰值 RSS 约 1.11 GiB；模型加载和审计也包含在总时间中。采用 1 个 worker、2 个可用 CPU，因为本轮验证共享相机输入，首个不通过就停止；未盲目并行执行其余无效输入。

## 复现命令与停止

以下操作只针对隔离仿真。输出目录必须不存在，来源变化须重新冻结并记录，不覆盖既有结果。

```bash
cd /home/zhuyupei/alicia_wa_full/.worktrees/protocol-v3-upgrade
sim_records='/home/zhuyupei/ssd_data/实验记录/Robot-Controller/maintenance/simulation_regular_boxes_20261104_r1'
sim_manifest="$sim_records/source_manifest_r7.json"

# 默认仅打印计划，不启动物理进程、不创建输出目录。
python3 -B -m simulation_validation.unknown_sensor_suite \
  --output "$sim_records/unknown_sensor_batch_new" \
  --source-manifest "$sim_manifest" --count 9 --seed 20261104

# 显式有限预检：每轮最长 90 秒，第一个输入失败立即结束批次。
python3 -B -m simulation_validation.unknown_sensor_suite run \
  --output "$sim_records/unknown_sensor_batch_new" \
  --source-manifest "$sim_manifest" --count 9 --seed 20261104 \
  --cpus 4,6 --timeout-sec 90

# 独立只读诊断：复用已经保存的物理状态，新增 mj_step 为 0。
python3 -B -m simulation_validation.isolation run \
  --output "$sim_records/camera_mesh_audit_new" \
  --source-manifest "$sim_manifest" --cpus 4,6 --timeout-sec 90 -- \
  -m simulation_validation.camera_model_audit \
  --sensor-run "$sim_records/sensor_pilot_r1"
```

前台按 `Ctrl+C` 停止，或向本命令 PID 发送 `SIGTERM`；隔离器终止自己的 worker 进程组，批次记录 `interrupted`。该新增入口的超时/停止行为沿用现有隔离器；本轮新入口未单独执行超时/人工中断试验，不能用旧测试冒充本轮覆盖。

历史 B 批次结束时，Windows 地址 `http://192.168.26.129:8766/` 保留了 `finished_mj_step` 会话 `mujoco-d02321a07ad64368b48c1d4e00d29218`，该批未发布新 ZIP。随后已另行发布上述 A 静态检查会话，四个 GET 保持原样，未复用历史会话身份。

没有连接设备/ROS/预测服务，没有修改生产部署、模型物理参数或成功判据，没有上传 GitHub。新场景形状/摆放/无限桌面按用户的独立仿真要求设置。
