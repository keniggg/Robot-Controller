# 2026-11-07 隔离接触实验交接

本页保留此前接触／抬升对照的历史结果。用户随后要求本阶段止于夹爪闭合，抬升与保持延期至电子皮肤阶段；当前操作和验收见 [闭合终点验证](CLOSURE_SCOPE_20261107.md)。下文旧会话身份不再代表当前显示会话，历史抬升结果不作为本阶段通过依据。

本轮实际运行并分析了请求级 A 模型物理诊断。新增 275799 个 `mj_step`，约 551.598 秒仿真时间；另有明确几何碰撞负例在运动前被拒绝（0 步）。这些数字不是完整自主抓取次数。完整视觉、补充观察、任务状态机的端到端成功尚未验收。

结果根目录：

`/home/zhuyupei/ssd_data/实验记录/Robot-Controller/maintenance/simulation_supplement_resume_20261107T023253Z`

可读分析：`contact_analysis_r197/analysis_summary.md`。结构化分析及原始轨迹引用：同目录 `results.json`。图：`object_lift_and_hold.png`。逐轮目录已分别保存 `analysis_review_r197.json` / `.md`；原结果和失败未覆盖。

| 对照 | 实际结论 |
|---|---|
| 原单点接触 | 同一请求目标只上升 0.121 mm，抬升失败 |
| multiccd，材料与驱动不变 | 两份不同失败请求分别上升 20.200 / 20.319 mm，满足原抬升判据 |
| 同输入重复 | 54763 步后的完整积分状态 SHA256 一致 |
| 抬升后保持原 ctrl 五秒 | 2500 个保持采样均有双侧接触、无桌面支撑，但目标下滑 12.429 mm；不宣称稳定抓取 |
| NoSlip3 单因素对照 | 第 52611 步夹指同步残差 0.501263 mm，超过原 0.5 mm 限制，真实停止；不采用 |
| 原数值碰撞负例 | 原接触模型仍复现目标穿入桌面 4.064 mm；多点接触下该现象消失，因此不能单独作为几何碰撞负例 |
| 明确 Link1/目标重叠负例 | 人工故障注入，明确区别于实测输入；原路径碰撞检查在物理推进前拒绝 |

只改变独立模型的数值接触选项，每次都核对 488 项编译数值字段。没有改变 CAD、质量、惯性、摩擦、驱动增益、重力、时间步长、50 mm 开口能力或安全门控。数值选项不是实机校准结果；两种派生模型均未晋升为任务资格模型。

原完整任务图仍受 `WSL_PREDICT_FAILED / SIMULATION_EXTERNAL_PREDICTOR_UNAVAILABLE` 阻断。原代码 `src/alicia_flexible_grasp_supervisor/scripts/remote_grasp6d_node.py` 的 promotion 分支保留依赖失败检查。未以空候选、历史预测或真机预测服务代替独立学习预测依赖。当前还存在 RGB 深度碎片所有权歧义；不能把 RGB 搜索窗口修正写成全部感知问题已解决。

## 当前显示与身份

地址 `http://192.168.26.129:8766/`，原四个 GET 保持：`/health.json`、`/manifest.json`、`/state.json`、`/viewer.zip`。Windows 接收与显示，Ubuntu 执行物理计算。

当前 run_id：`mujoco-c36b93e21dc046328d581a6cdeef457e`。这是已经失败结束的 NoSlip3 诊断，不是实时推进或抓取成功。当前模式 `finished_mj_step`；sequence=2632，cycle=0，simulation_time_sec=105.22199999993617，real_mj_step_calls=52611。状态中已补充原始停止原因；没有增加序号或修改积分状态来刷新面板。

- model.xml SHA256：`7fd8f91d3ad1ccfefb3885a7035ab6f5d450e2f154eff8aff0ccdcefdfaa6c5c`
- manifest SHA256：`40eae2044d92841c6c4ef323928964e481a2d86bbbfc5f1fe1afa9035c56a973`
- viewer.zip SHA256：`064841fb7452a59df3921808dacd65aff54de97ad899552ee3350f1daf8ef30a`

以 `http_final_identity_r199.json` 的实际 HTTP 读回核验为准。新会话的 ZIP、模型、manifest、初始化 frames 均按身份冻结，未修改运行中的哈希文件。用户无需手动搬运 ZIP；本任务没有替 Windows 验证窗口或显卡。

显示服务：`simulation-A-display-20261106-resume-r6.service`。日志在结果根下 `display_service/stdout.log`。没有安排显示服务到期、关机或自动继续实验；物理批次均有边界并已结束。

## 单轮诊断的正常启动与停止

下面按最新授权复用已录制请求，仅推进到原双侧接触闭合边界；不运行抬升／保持，也不是完整自主抓取。默认先打印计划。每次运行必须新目录、新 run_id；不会自动重试。

```bash
cd /home/zhuyupei/alicia_wa_full/.worktrees/protocol-v3-upgrade
SIM_RECORD_ROOT='/home/zhuyupei/ssd_data/实验记录/Robot-Controller/maintenance/simulation_supplement_resume_20261107T023253Z'
SIM_NEW_RUN="$SIM_RECORD_ROOT/manual_closure_$(date -u +%Y%m%dT%H%M%SZ)"
python3 -B -m simulation_validation.prediction_run plan \
  --output "$SIM_NEW_RUN" \
  --source-manifest "$SIM_RECORD_ROOT/source_manifest_r204.json" \
  --source-launch "$SIM_RECORD_ROOT/closure_only_launch_r201.json"

# 显式运行一轮；源码或存储身份变化会拒绝，不绕过校验。
python3 -B -m simulation_validation.prediction_run run \
  --output "$SIM_NEW_RUN" \
  --source-manifest "$SIM_RECORD_ROOT/source_manifest_r204.json" \
  --source-launch "$SIM_RECORD_ROOT/closure_only_launch_r201.json"
```

在另一终端停止本轮时，将 `SIM_NEW_RUN` 设为本轮实际目录，再创建已有的本地停止标记。该标记由物理所有者读取，保存结果后退出，不是 HTTP 控制接口：

```bash
touch "$SIM_NEW_RUN/physics/display_stop.json"
```

显示服务的独立管理命令（不涉及真实节点）：

```bash
systemctl --user status simulation-A-display-20261106-resume-r6.service
systemctl --user stop simulation-A-display-20261106-resume-r6.service
```

显示启动器拒绝复用已有输出目录，因此停止后不能直接 `systemctl start` 复用旧 ExecStart。恢复显示须使用新的日志目录，命令见 [闭合终点验证](CLOSURE_SCOPE_20261107.md)；正在运行的显示服务无需重启。

## 来源、验证和性能

源码冻结：`source_manifest_r193.json`（实际 NoSlip 物理实验）和 `source_manifest_r196.json`（结束原因展示、分析）。完整来源包 `source_archive_r193.tar.gz` 已逐文件读回校验；各版本精确差异包引用同一基础包，见 `source_archive_deltas_receipt_r198.json`。没有覆盖当前工作树来恢复旧版本。

本轮新增/修改：`contact_numerical_model.py`、`post_lift_hold_diagnostic.py`、`prediction_terminal.py`、`prediction_run.py`、`prediction_display.py`、`contact_review.py` 及对应测试。此前当前帧 RGB 搜索适配仍仅限隔离验证、默认不启用；生产源码校验未变化。

构造输入软件测试的实际输出分别为：r186 8 passed / 0.30s；r191 9 passed / 0.32s；r193 11 passed / 0.30s；r196 8 passed / 0.33s。存在重复测试，不相加宣称独立用例数。r197 真实轨迹分析已完成，隔离外层耗时 19.066s。软件测试不算物理试验或端到端任务。

multiccd 抬升轮：物理步 P50/P95=36.618/58.9305 μs，physics-only RTF=50.1766；物理步总耗时 2.1828s、控制器 1.4416s、序列化 1.8505s、状态发布 2.1832s，整个评估 34.2614s。保持轮物理步 P50/P95=38.674/67.0312 μs，physics-only RTF=46.5371，整个评估 38.7392s。分类耗时存在嵌套，不能相加；未独立测量的等待耗时保留 null。Windows 显示帧率未当成物理性能。

参考：[MuJoCo 3.2.3 多接触点检测](https://mujoco.readthedocs.io/en/3.2.3/XMLreference.html#option-flag-multiccd)、[求解器与慢速滑移说明](https://mujoco.readthedocs.io/en/3.2.3/modeling.html#solver-settings)。NoSlip 是数值后处理，本次实际触发原约束拒绝，不能用文档或单次抬升通过代替模型资格和真实世界一致性验证。
