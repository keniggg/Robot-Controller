# A 模型真实物理基线（2026-11-04）

后续用户授权的动力学对照、RGB-D/关节面板及完整任务泛化验收差距，见 [A_STABILITY_AND_GENERALIZATION.md](A_STABILITY_AND_GENERALIZATION.md)。下文保留当时3步失败的原始结论，不代表最新持位结果；完整自主抓取仍未通过。

本轮实际执行了一次隔离 MuJoCo 3.2.3 物理基线，3 次 `mj_step`、0.006 秒仿真后触发 `PHYSICAL_APERTURE_LIMIT` 并停止。未启动后续显示批次，没有自动调参或重试。抓取、闭合、抬升与自主视觉/规划闭环均为 BLOCKED / 未验证，`success=null`、`lift_success=null`，不能写成抓取失败或成功。

记录根（目录名为 UTC 时间戳）：`/home/zhuyupei/ssd_data/实验记录/Robot-Controller/maintenance/simulation_A_physics_20261105T072221Z`。

## 来源与实际修改

用户确认的静态 A run_id `mujoco-52e0885f9ada4c02bc3637370d7edf99`、模型 SHA256 `cc2cf099ce36a5e02f6e8d43939f3cb8a1d61c92cf8c9cfba7a7007994ea0c3f`、ZIP SHA256 `930af8c6713eb164214e201c8d80462fab226411075bedf938a665fa8e445ed2` 均已核对。十个 CAD 资产逐个保留原字节和哈希，原静态会话与历史 B 失败参考未改。

- `a_dynamic_model.py`：在独立副本增加 `diagnostic_target_free` 和8个位置驱动。控制增益来自原 `tools/mujoco_digital_twin_server.py::_inject_actuators`，力限来自 A 原关节；控制范围将 A 每指位移限定为25 mm。保留原关节物理范围，并在步进后检查实际 CAD 开口不超过50 mm。
- `a_physics_worker.py`：只在初始化/重置设置 qpos；步进期间复用原 `_command_arm_joint_positions` 写 ctrl，并逐步检查 qpos/qvel 未被控制函数改写。原 `_numerical_instability_events` 检查保留；没有调用原会逐帧规定关节位置的抬升函数。
- `a_physics_run.py`：默认仅输出计划，显式 run 才执行；复用原隔离器、打包与 `publication.publish` 原子发布。单一发布所有者，有5秒物理推进看门狗、轮数与120秒总预算。多轮入口要求先提供同源码、同配置且未发生数值/越限停止的一轮基线。
- `visual_package.py`：为 A 组件包如实说明初始化帧范围。Windows 自动桥接器仅同步 scene 数据，不执行包内新 Python/CMD/PS1。
- `test_a_dynamic_contracts.py`：构造契约和禁止悄悄改质量、摩擦、时间步长等测试。

质量、惯量、几何、接触数值、重力、时间步长、求解器配置均与静态 A 编译结果逐项比较。保持原 timestep=0.002秒、gravity=[0,0,-9.81]、Euler积分器和原摩擦锥；没有套用旧后端的 `implicitfast/elliptic` 配置。目标质量0.020 kg，新增freejoint后真正参与动力学；支撑面 mocap 位姿在推进期间逐步核对未动，未施加额外托举力。

新状态布局为 nq=15、nv=14、nu=8、state_spec=8191、state_size=139。内部 XML 名仍为 `alicia_D_v5_5`。这是一份完整 A CAD 下的受限持位/自由目标组件模型，并非已校准完整抓取系统。

## 实际结果与归因

| 步 | 仿真时间 ms | 最大机械臂关节速度 rad/s | 实测开口 mm | 目标高度 mm |
|---:|---:|---:|---:|---:|
| 1 | 2 | 0.21949 | 49.999494 | 14.891220 |
| 2 | 4 | 9.69181 | 49.999488 | 14.889834 |
| 3 | 6 | 102.86673 | 50.001350 | 14.887974 |

冻结开口判据为50 mm，数值比较epsilon为1e-9 m；第3步超过上限约1.35 µm并立即停止。开口越限是首个实际触发的停止条件。控制目标在三步中完全不变，最后已有7个驱动到达力限，关节速度快速增大；MuJoCo BADQPOS/BADQVEL/BADQACC 警告在停止前尚未出现。因此不能只凭“无NaN/无引擎警告”把持位判为稳定。

目标三步都测得支撑接触，末步支撑法向力合计约0.194397 N，位置下降约4.02 µm。这些是 MuJoCo 接触解算值，只覆盖6 ms，不能证明长期稳定；没有目标/夹指接触或抬升检查，滑移等未判定字段为null。

发现的模型问题：

1. 原生产 URDF 的 left_finger 有 `mimic right_finger, multiplier=-1`，静态A及本派生MJCF未包含 equality。第3步两指位置之和偏离零约31.456 mm。两个独立伺服目标相反，仍不等同于联动约束已建立。
2. 初态基座碰撞网格与Link1重叠约12.600 mm，MuJoCo算得约2.3425e8 N法向反力。该值不能解释为真实机械臂受力，也不能把这份静态导入模型直接称为动力学校准通过。
3. 此次保留静态A的Euler配置，而既有后端 `_inject_options` 使用 implicitfast/elliptic；旧增益在当前A惯量/求解配置下的稳定性未获证明。

以上是独立、具体的建模缺口；本轮没有追加对照试验，不能量化各自对速度增长的因果贡献。没有修改碰撞过滤、联动、求解器或增益来取得通过。后续10轮/120秒显示验收批次未满足启动条件，决定保存在 `batch_decision.json`。

## 性能与验证范围

| 实测项 | 结果 |
|---|---:|
| mj_step次数 / 累计仿真时间 | 3 / 0.006 s |
| 物理步 p50 / p95 | 113.858 / 128.3993 µs |
| 物理步累计耗时 / physics-only RTF | 0.347534 ms / 17.2645 |
| 控制器 | 0.213556 ms |
| 状态、接触与观测计算 | 0.996284 ms |
| JSON序列化 | 0.541389 ms |
| 轨迹、推进记录与状态发布IO | 3.401992 ms |
| 故意节拍等待 | 0.320918 ms |
| 宿主打包 / 原子发布 | 616.780 / 228.906 ms |
| 宿主本轮总墙钟 | 3.791851 s |

仅3个物理步，不能作为稳态吞吐或完整抓取性能基准；RTF只除以真实 `mj_step` 耗时，不使用Windows FPS。模型加载、发布屏障等待和进程资源另外保存，不能混算到物理步性能。

5项 Mock/模型构造契约测试通过，pytest 0.04秒；真实完整A模型编译审计通过，新增物理步0；本轮物理试验真实3步，但未通过持位/限值验收；完整任务闭环0次。隔离器通过，未发现源码变动、导入越界或网络/设备边界尝试。新看门狗的人工中断与故意挂死注入本轮未单独测试，不能用正常退出替代该覆盖。

已在当前Codex任务读取 `baseline_r1/results.json`、`physics/worker_results.json`、逐步轨迹、模型审计、HTTP采样，综合结论写入 `structured_analysis.json`。

## HTTP 与会话身份

地址：`http://192.168.26.129:8766/`，四个只读 GET 与 schema=1 保持。当前服务 `simulation-A-physical-display-20261104-r1.service`；物理进程已结束，保留真实 `finished_mj_step`、sequence=2、cycle=0、time=0.006。

```text
run_id: mujoco-0f188c00a0394825930a20142595f276
model_sha256: d6cea7c324f3a22bf45368960e0abf7429a80dbe8933375039c4a5fbf963e154
manifest_sha256: e08779855736ed05bd2feae20e308a3de92173d3430d120a6eb3e5ac214f807b
viewer.zip_sha256: 1a98a1959d5593ad02cab1ec8040675e130f04e1e6912f7cbbf952db5ad02d82
```

ZIP中frames.json是一份当前派生模型真实初始化的mj_getState快照，明确是0物理步的预备范围；完整推进轨迹另存 `baseline_r1/physics/round_00/trajectory.jsonl`。模型、manifest、frames、ZIP封存后未修改。实际动态状态逐步采集并原子发布；没有计数心跳、qpos动画、抬起目标或移动桌面。

HTTP观察器验证了新旧发布切换及新包/模型/记录身份一致、manifest稳定，无HTTP错误。但本轮很快停止，新会话216次/约5秒HTTP采样只观察到finished。不能记为通过实时推进观察或Windows自动开窗验收；没有为展示而重复异常实验、修改WAITING_FOR_PHYSICS或要求用户手动搬ZIP。用户截图证明的是之前静态会话窗口和其显示的4070 renderer，本次未替Windows验收动态窗口。

## 正常入口与停止

以下命令仅用于明确需要时复现这次基线；当前失败后没有自动执行第二轮。去掉 `run` 即为只读计划。新输出路径必须不存在，来源变化需重新冻结。

```bash
cd /home/zhuyupei/alicia_wa_full/.worktrees/protocol-v3-upgrade
a_records='/home/zhuyupei/ssd_data/实验记录/Robot-Controller/maintenance/simulation_A_physics_20261105T072221Z'
a_publications='/home/zhuyupei/ssd_data/实验记录/Robot-Controller/maintenance'
a_static="$a_publications/simulation_automation_20261104_r1/static_A_display_r1"
python3 -B -m simulation_validation.a_physics_run run \
  --output "$a_records/baseline_manual_new" --source-manifest "$a_records/source_manifest_r1.json" \
  --static-scene "$a_static/capture/scene" --static-zip "$a_static/package_r2/viewer.zip" \
  --publication-root "$a_publications" \
  --publication-pointer "$a_publications/simulation_automation_20261104_r1/serving/current.json" \
  --rounds 1 --round-sim-sec 4 --max-wall-sec 120 --cpus 4,6
```

前台运行时使用 Ctrl+C 正常请求停止；入口只终止自己的隔离worker并保存状态。当前没有正在推进的物理任务，不要照旧PID杀进程。停止当前只读服务：

```bash
systemctl --user stop simulation-A-physical-display-20261104-r1.service
```

只读服务恢复命令和实际systemd启动参数在记录根 `display_start.json`。未设置关机或自动新实验，没有使用子代理，没有连接硬件/ROS/生产预测服务，没有更改生产部署或上传GitHub。
