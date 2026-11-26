# A 动力学、可观测性与完整任务验收差距

本轮已完成有边界的真实动力学对照、只读 RGB-D/关节/阶段面板与场景覆盖检查。**完整未知物体抓取尚未执行，抓取成功率与完整任务完成率均未评估，不能部署到真机。** 用户要求的强鲁棒性指整条抓取任务，而不是持位稳定或测试数量。

记录根：`/home/zhuyupei/ssd_data/实验记录/Robot-Controller/maintenance/simulation_A_stability_20261105T081600Z`。本页后续称为 `D`。旧的3步越限基线仍保留，见 [A_PHYSICS_EXPERIMENT.md](A_PHYSICS_EXPERIMENT.md)，没有改写历史结果。

## 修改与来源

所有代码仅在 `simulation_validation`，生产源码只读导入。没有连接真实设备、相机、ROS master 或生产预测服务，没有 GitHub 上传或部署。

| 文件 | 实际改动 |
|---|---|
| `a_model_semantics.py` | 在独立 A 副本恢复原 URDF 的反向夹指 mimic，以及原 SRDF 的 base/Link1 相邻碰撞语义；八组有限因子对照加入 implicitfast 积分器。 |
| `a_dynamic_model.py` | 全部 A CAD 哈希与原物理数值逐项验证；记录积分方法差异、驱动来源、freejoint 与未校准假设。 |
| `a_physics_worker.py`, `a_physics_run.py` | 实测稳定性、独立初态、真实 RGB-D/关节遥测、最终实际物理步发布；保持看门狗、限位与单一发布所有权。 |
| `a_stability_study.py` | 默认只读计划，显式运行八组冻结对照，无自动调参或追加试验。 |
| `live_telemetry.py`, `display_dashboard.html`, `display_relay.py` | GET `/` 提供彩色图、固定色标深度图、8个关节实测值与阶段/阻塞原因；原四个 GET 保留，不增加控制接口。 |
| `centered_scene_catalog.py` | 固定相机安装、不同初态和九个视野区域、全目标边界预检；每个样本独立随机流，解除放置面与图像列的固定配对。名称沿用历史，已不要求居中。 |
| `generalization_audit.py` | 从实际结果区分几何预检、动力学组件和完整任务；拒绝重复计数及把组件结果改标为抓取成功。 |

原质量、惯量、摩擦、重力、2 ms 时间步长、CAD、50 mm 最大开口与安全余量没有改变。初始开口45 mm属于初态设置，并非扩大夹爪能力。积分器属于本次明确记录的数值方法对照；原 Euler 失败完整保留，不能说求解设置完全未变。候选伺服增益来自既有后端，尚未完成 A 实机标定。

world/Link1 的排除只在 world 的唯一碰撞几何确为原 base_link 网格时允许；桌面独立位于 detected_support，不被排除。如果 world 多出碰撞物，构造检查拒绝。增加 mimic 后 nq=15、nv=14、nu=8、state_spec=8191、state_size=140。

## 已运行结果

| 记录 | 真实范围 | 结果 |
|---|---|---|
| `comparison_r1` | 8组完整 A 动力学组件对照 | 4组 Euler 在第2步触发 ARM_SPEED_DIVERGENCE；4组 implicitfast 完成2000步/4秒。只证明本条件下持位稳定。 |
| `display_batch_r1` | 同配置10轮，各4秒 | 20,000步、40秒仿真，10轮稳定性通过；不包含抓取动作。 |
| `dashboard_live_r1` | 1轮20秒 | 10,000步、100组实际虚拟 RGB-D 帧；持位通过。 |
| `centered_display_r4` | 另一初始姿态，1轮20秒 | 10,000步、100组 RGB-D；最终状态精确发布到20秒/10,000步。该目标较远，不满足后续新增的 D405 名义基准范围，保留为组件显示记录。 |
| `interior_catalog_r5` | 54组运动学预检，0 mj_step | 6组通过几何预检；旧抽样有放置面/图像列绑定问题，保留原结果。 |
| `interior_catalog_r6` | 解除因素绑定后的54组预检，0 mj_step | 2组通过且均在中心区域；52组拒绝，周边区域尚未建立有效覆盖。 |

本轮总计20个物理组件轮次、48,008次真实 mj_step、96.016秒累计仿真；16轮稳定性通过、4轮真实发散停止。**完整抓取0轮，不能把16/20当抓取成功率。** 不同积分方法对照也不能混为同一算法的成功率样本。

4秒是持位组件试验的仿真时域：2 ms × 2000步；不是强制四秒完成抓取。物理时间由引擎真实积分推进，墙钟耗时取决于计算、渲染、记录与节拍。完整任务必须按原阶段完成条件、阶段超时及总预算终止；不能通过压缩动作时序来满足4秒。

最新54组拒绝：24组目标边界超出图像内区，10组射线/距离不合适，9组初始关节越限，7组视线未朝支撑面，1组超出 D405 名义基准范围，1组初态碰撞。有效样本集中在中心区域说明当前覆盖不足，不是周边抓取失败。相机相对腕部的矩阵误差上界2.22e-16，未为摆放目标移动相机。

## 性能和显示

`centered_display_r4` 的20秒持位实测：

| 项目 | 值 |
|---|---:|
| 物理步 p50 / p95 | 50.9735 / 119.9989 µs |
| mj_step 累计墙钟 | 0.624310686 s |
| physics-only RTF | 32.0353 |
| 控制器 / 观测计算 | 0.381893 / 2.709294 s |
| JSON序列化 / 轨迹与状态发布IO | 1.520963 / 7.139029 s |
| 故意等待 | 0.073241 s |
| 含初始化、渲染、发布的宿主总墙钟 | 34.146860 s |

RGB-D按仿真时间5 Hz采集，状态按仿真时间25 Hz发布；软件渲染及IO会影响实际墙钟刷新率。图像是真实渲染结果，原始深度另存 `.depth.npy`，深度色标固定0.10–1.50 m，未逐帧自动拉伸。显示图像尚未送入算法。Windows显示 FPS 与物理RTF无关。

面板：<http://192.168.26.129:8766/>。同页提供RGB-D、关节和任务阶段；这是浏览器诊断面板，未擅自安装或改写 Windows 原生查看器。Windows 自动桥接器仍只同步模型与状态，不执行新 ZIP 内代码。用户已提供原生窗口截图；本任务没有独立验证 Windows GPU 或该网页的本机渲染性能。

最终服务仍 active，物理轮次已结束，状态如实为 finished_mj_step。当前包身份：

```text
run_id: mujoco-11a2d9f3a29d4fbfb4c1a9a4febc414f
model_sha256: 9cbe90da4ce73a4246cbad7ac806fe3a158969847bf9a5bbfde0a60072e25519
manifest_sha256: d7f4933a370bc3c35c2a1d74afdd65bfd5278014b17015f226614aaa8b8d61a4
viewer.zip_sha256: 9abaf1c29e3dec3ac26eb3a91cfe5bb7c219219a7f223823857d2f8c1e1b86fd
```

`centered_display_http_r4.json` 保存8秒以上真实 live 采样：sequence 15→163、time 0.562→6.482、相机帧2→32。`final_http_verification_r6.json` 保存结束后连续5秒状态采样、ZIP全部12项文件哈希、manifest与唯一初始化帧一致性；finished状态没有伪造心跳。完整轨迹在各轮 `trajectory.jsonl`，发布包中的frames.json保持不变。

## 全任务鲁棒性验收要求与阻塞

目标是“感知→补视决策→路径规划→接近下降→闭合→规定的结果确认”的完整任务。抓取成功率衡量是否达到冻结的物理夹持判据；任务完整完成率还要求原状态机按规定走完、没有超时或缺失反馈。当前按用户限定先不做未知物体抬升验收；没有抬升不能记作抬升完成。

每轮先冻结算法/逻辑版本、模型、参数、成功判据、场景清单和随机种子。保留独立的未参与调参场景；按尺寸形状、初始关节姿态、视野区域、物体方向、颜色相似背景、光照、深度噪声/缺测和通信延迟分层报告。分别保留未运行、输入拒绝、规划失败、夹持失败、超时和安全停止；不可通过删除困难样本、重试只留成功或降低判据提高比率。完整任务试验不存在时成功率为null。具体成功率目标和统计置信要求应在完整批次前冻结，不由现有持位结果反推。

当前首要缺口不是试验数量：

1. A 虚拟光学模型尚未验收。原STL中心光轴约7.635–7.750 mm处穿过几何面，面法线与当前光轴约29.924°；这些数据尚不能证明该面是透明光窗，也不能证明实际相机被挡。厂家给出 D405 深度原点相对前玻璃为-3.7 mm，说明“光心在外壳内部”本身不能直接判成真实遮挡。参见 [D400官方数据表，表4-16](https://realsenseai.com/wp-content/uploads/2024/10/Intel-RealSense-D400-Series-Datasheet-October-2024.pdf)。现有检查未放宽，手眼和CAD未移动；不能从照片估计一个新外参后宣称校准成功。
2. 完整生产 ModeAwareGraspTaskNode、感知、补视、MoveIt 与虚拟驱动尚未接成闭环。历史回放 transport 只重放回调，遇到未记录动作主动拒绝；不能把它改成总返回成功的规划器。MoveIt库虽已安装，但这不等于无ROS连接的规划/执行适配已验收。
3. 现有生产无抬升结果确认要求真实来源的双侧触觉及新鲜连续样本。不能将仿真力标成实机触觉、设 `/tactile/simulate=false` 绕过来源检查。隔离仿真必须另行记录物理接触证据及其来源，明确哪些硬件确认环节尚未覆盖，生产门控保持原样。
4. 原物理后端的部分运动路径会逐帧规定qpos/qvel，本任务禁止调用这些路径。必须通过受限ctrl和实际反馈执行，当前只有持位控制经过验证。

因此本轮不再追加重复持位轮数，不自动部署。下一步研发的验收对象是上述完整闭环；每个有限批次都要读取失败记录，修正对应算法/状态交接，再做目标回归和独立场景验证。组件通过不能替代这一步。

## 实际测试与复现

`contracts_r1` 16项通过；`generalization_contracts_r6` 22项通过（0.31秒，隔离总墙钟1.46秒）。另有真实发布契约、页面JS语法与DOM状态测试；这些是软件/契约测试，不是完整任务。

初次显示契约有5个测试因缺少SIM_AUTOMATION_ROOT失败；补充真实发布描述后4个通过，剩余只读计划测试因CPU affinity不含默认CPU失败，后以宿主只读方式完成验证。失败日志均保留，没有将失败初跑覆盖成通过。网页DOM检查不是浏览器视觉验收。主动挂死/人工停止注入未在本轮新增执行。

下列命令输出目录必须不存在；不覆盖已有结果。源码变化后先按既有生产审计重新冻结。当前代码对应 `D/source_manifest_r6.json`。

```bash
cd /home/zhuyupei/alicia_wa_full/.worktrees/protocol-v3-upgrade
sim_records='/home/zhuyupei/ssd_data/实验记录/Robot-Controller/maintenance/simulation_A_stability_20261105T081600Z'
sim_source='/home/zhuyupei/ssd_data/实验记录/Robot-Controller/maintenance/simulation_automation_20261104_r1'

# 默认只读计划；这是持位组件入口，不是完整抓取。
python3 -B -m simulation_validation.a_physics_run \
  --output "$sim_records/new_component" --source-manifest "$sim_records/source_manifest_r6.json" \
  --static-scene "$sim_source/static_A_display_r1/capture/scene" \
  --static-zip "$sim_source/static_A_display_r1/package_r2/viewer.zip" \
  --publication-root '/home/zhuyupei/ssd_data/实验记录/Robot-Controller/maintenance' \
  --publication-pointer "$sim_source/serving/current.json" \
  --profile mimic_adjacent_implicit --opening-m .045 --qualify-stability \
  --telemetry-rgbd --rounds 1 --round-sim-sec 20 --max-wall-sec 120 --cpus 4,6
# 明确需要新的组件实验时，在模块名后加 run；Ctrl+C 停止该轮。

# 显式无动力学预检，不是抓取，不重试被拒绝的场景。
python3 -B -m simulation_validation.isolation run \
  --output "$sim_records/new_geometry_preflight" --source-manifest "$sim_records/source_manifest_r6.json" \
  --cpus 4,6 --timeout-sec 60 -- -m simulation_validation.centered_scene_catalog \
  --static-scene "$sim_source/static_A_display_r1/capture/scene" \
  --static-zip "$sim_source/static_A_display_r1/package_r2/viewer.zip" --seed 20261105 --count 54

# 正常停止当前只读服务，不涉及任何生产进程。
systemctl --user stop simulation-A-dashboard-20261105-r1.service

# 需要恢复显示服务时使用新的输出目录；当前服务正常时不要重复启动占用端口。
python3 -B -m simulation_validation.display_service run \
  --output "$sim_records/new_display_service" \
  --publication-root '/home/zhuyupei/ssd_data/实验记录/Robot-Controller/maintenance' \
  --publication-pointer "$sim_source/serving/current.json" --listen 192.168.26.129 --port 8766
```

显示日志：`D/dashboard_service/stdout.log`、`D/dashboard_supervisor.log`；原 systemd 启动参数在 `D/dashboard_start.json`。显示服务无短时到期，直到显式停止、进程异常或虚拟机重启；物理实验已经有界结束。Windows无需手动搬运ZIP。全部逐轮结果、事件、配置快照、真实轨迹、资源记录和本次实际读取的覆盖审计都保存在D。
