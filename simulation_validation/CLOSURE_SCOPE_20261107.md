# 本阶段止于夹爪闭合

用户要求暂不验证抓取后的抬升，待加入电子皮肤后继续。本次只修改独立 `simulation_validation`：保留原有 IK、参考路径碰撞、受限控制和接触检查，真实推进到双侧接触闭合后退出。生产源码、安全门控、CAD、质量、摩擦、驱动、重力、时间步长和 50 mm 开口能力均未修改。未连接硬件、ROS、相机或生产预测服务，未处理电子皮肤工作。

结果根目录：`/home/zhuyupei/ssd_data/实验记录/Robot-Controller/maintenance/simulation_supplement_resume_20261107T023253Z`。

## 实际结果及范围

| 用例 | 实际 mj_step | 仿真秒 | 结果 |
|---|---:|---:|---|
| r201 原传感输入的规划请求 | 52546 | 105.092 | 双侧接触闭合，停止 |
| r202 另一份已有输入 | 36959 | 73.918 | 双侧接触闭合，停止 |
| r202 明确构造的几何碰撞负例 | 0 | 0 | 原路径检查拒绝，MUJOCO_COLLISION |

共 89505 个真实物理步，179.010 秒仿真时间。两轮均在桌面支撑下闭合；未验证离桌保持或防滑。基线全部 52546 行物理轨迹与历史原数值模型前缀逐字段相同，只排除实际步进耗时字段。全部新轨迹均无 `lift` / `lift_hold` 阶段，`lift_tested=false`、`lift_success=null`、`full_task_success=null`。完整自主任务次数仍为零，不能以两次闭合组件通过宣称泛化成功率。

这两轮使用原感知输出的规划请求与已有受限控制器，没有重新作本轮补视判断。完整补视状态机目前仍受到隔离学习预测依赖缺失阻断；原 `WSL_PREDICT_FAILED / SIMULATION_EXTERNAL_PREDICTOR_UNAVAILABLE` 未被绕过。历史抬升失败和数值对照原件保留，延期阶段没有改判为成功。

实际读回分析：`closure_analysis_r204/analysis_summary.md`、`results.json`。每轮原始 `steps.jsonl.gz`、约束轨迹、配置、结果、事件、完整末态及模型资产均由对应结果引用。r203 是前一版只读分析：零物理步负例的 P50/P95 原记作 0，r204 修正为未测量的 null；物理结果和轨迹未改变。

构造输入软件检查：`closure_boundary_tests_r200/stdout.log`，实际输出 **14 passed in 0.35 seconds**。它们不是 14 次物理实验。真实物理试验、零步碰撞拒绝和只读轨迹审阅分别记录。

## 性能

| 实际测量 | r201 | r202 第二份输入 |
|---|---:|---:|
| 物理步 P50 / P95，微秒 | 45.6045 / 91.36175 | 42.936 / 86.4447 |
| 物理步累计耗时，秒 | 2.773448 | 1.847654 |
| physics-only RTF | 37.8922 | 40.0064 |
| 控制器，秒 | 1.677941 | 1.178150 |
| 轨迹序列化，秒 | 1.848072 | 1.269783 |
| 状态发布，秒 | 2.854156 | 1.947316 |
| 整个评估，秒 | 34.277046 | 23.699080 |

分类计时可能嵌套，不能相加。等待没有独立测量，保留 null。Windows 显示 Hz 没有作为物理性能。

## 显示及当前状态

地址 `http://192.168.26.129:8766/`；原四个只读 GET、schema=1、MuJoCo 3.2.3 保持。Ubuntu 真正步进，Windows 根据真实状态显示，本任务没有替 Windows 验收窗口或 GPU。

r201 run_id：`mujoco-9adbe0e8c74d4cff8b9c565aa3e1c367`。连续七秒 HTTP 样本的 sequence 从 987 到 1514、物理步从 19721 到 30261、仿真时间从 39.442 到 60.522 秒，均为实际物理进度，见 `http_closure_live_samples_r201.json`。

本次有限批次已结束，显示服务仍在；最后发布的是碰撞负例 `mujoco-b557e31c9bed4561b124b5bfab2e3e26`，`finished_mj_step`，0 步，sequence=0。这是真实运动前拒绝，不是实时停留或伪造的抓取成功。原四个 GET 均读回 200，ZIP 中 manifest 与 HTTP 逐字节相同，模型、全部资产及真实初始化帧核验通过，见 `http_closure_final_identity_r203.json`。

- model.xml SHA256：`731bb8e8473edc713fb1dfb0d3f5fa7aea4b5961521ed5451b94066a0d85b373`
- 当前 manifest SHA256：`75e497341bbeb307736af358eb26c42bde4edae2e27ace9f77a4694af57caa78`
- 当前 viewer.zip SHA256：`8fe3de4644e600618c85e74ad111e3a61a8c88ff744c9f3b175593c22c192ac4`

源码位置：`closure_only_diagnostic.py`、`a_twin_evaluator.py`、`prediction_run.py`、`prediction_display.py`、`prediction_terminal.py`、`closure_review.py`、`test_closure_only_diagnostic.py`、`AGENTS.md`。物理实验冻结于 r200，只读分析冻结于 r204。精确差异包与来源索引留在同一结果根；原有 r193 完整来源包作为基础，不覆盖当前源码以恢复旧版本。

## 有界单轮启动与停止

现有显示服务活动时不要重复启动。以下物理入口先打印计划，再明确运行一轮；每次使用新目录和新 run_id。源码变化会拒绝旧冻结来源，不能绕过该检查。

```bash
cd /home/zhuyupei/alicia_wa_full/.worktrees/protocol-v3-upgrade
SIM_RECORD_ROOT='/home/zhuyupei/ssd_data/实验记录/Robot-Controller/maintenance/simulation_supplement_resume_20261107T023253Z'
SIM_NEW_RUN="$SIM_RECORD_ROOT/manual_closure_$(date -u +%Y%m%dT%H%M%SZ)"
python3 -B -m simulation_validation.prediction_run plan \
  --output "$SIM_NEW_RUN" \
  --source-manifest "$SIM_RECORD_ROOT/source_manifest_r204.json" \
  --source-launch "$SIM_RECORD_ROOT/closure_only_launch_r201.json"
python3 -B -m simulation_validation.prediction_run run \
  --output "$SIM_NEW_RUN" \
  --source-manifest "$SIM_RECORD_ROOT/source_manifest_r204.json" \
  --source-launch "$SIM_RECORD_ROOT/closure_only_launch_r201.json"
```

本轮物理停止：在另一终端把 `SIM_NEW_RUN` 指向实际运行目录，执行 `touch "$SIM_NEW_RUN/physics/display_stop.json"`；已有物理看门狗会保存终止结果后退出。没有增加 HTTP 控制接口。

查看／停止当前只读服务：

```bash
systemctl --user status simulation-A-display-20261106-resume-r6.service
systemctl --user stop simulation-A-display-20261106-resume-r6.service
```

仅当服务确实已停止、8766 无本项目监听时恢复显示；入口要求新输出目录，不可重新使用旧日志目录。下面以前台方式启动，正常停止用 Ctrl+C，不启动物理实验或真实节点：

```bash
SIM_MAINTENANCE='/home/zhuyupei/ssd_data/实验记录/Robot-Controller/maintenance'
SIM_DISPLAY_OUT="$SIM_MAINTENANCE/simulation_display_restore_$(date -u +%Y%m%dT%H%M%SZ)"
python3 -B -m simulation_validation.display_service run \
  --output "$SIM_DISPLAY_OUT" \
  --publication-root "$SIM_MAINTENANCE" \
  --publication-pointer "$SIM_MAINTENANCE/simulation_automation_20261104_r1/serving/current.json" \
  --viewer-upgrade-manifest "$SIM_MAINTENANCE/simulation_source_trajectory_20261106T071137Z/windows_local_rgbd_upgrade_r50/viewer-upgrade.json"
```

未安排自动重试、无限实验、部署、上传、关机或新的暂停计时。电子皮肤和抬升阶段留待用户后续指令。
