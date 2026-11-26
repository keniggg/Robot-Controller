# Ubuntu 隔离自动实验（2026-11-04）

本入口运行固定次数的原 MuJoCo 后端，等待完成或超时，读取原结果并生成摘要后退出。它不自动修改代码、不依据物理失败添加重试、不启动生产抓取。HTTP 显示服务独立常驻，服务存活不代表物理实验仍在运行。

## 入口与界限

- `experiment_runner.py`：默认 `plan` 只读；显式 `run` 最多接收 10 个预先列出的 fixture case。每轮 1 次参考采集加 1–5 次预定测量；每个隔离 worker 有 0–1800 秒的明确超时（默认 120 秒）。异常、超时或操作者停止时保存已知结果并终止后续轮次。
- `experiment_capture.py`：复用 `visual_capture.prepare_context` 及原 `tools/mujoco_digital_twin_server.py`。所有物理状态来自 MuJoCo 3.2.3 的真实 `mj_step`；没有重新实现抓取算法。
- `publication.py`、`display_service.py`、`display_relay.py`：校验完整新会话后原子替换一个发布指针，服务仅提供原 GET 路径及首页，没有控制接口。
- 不连接真实机械臂、相机、ROS 或预测服务；bwrap 私有网络/设备、只读生产树、seccomp、导入与来源核验保持。实验默认 CPU 4 单核，BLAS 单线程、Nice=10；资源不足时应显式调整 CPU/实验安排。

当前实验根：

```text
/home/zhuyupei/ssd_data/实验记录/Robot-Controller/maintenance/simulation_automation_20261104_r1
```

当前显示地址 `http://192.168.26.129:8766/`；unit 为 `simulation-auto-display-20261104-r1.service`。根目录和挂载身份已按 SSD 规则核验，没有系统盘回退。

## 每轮的固定两段与发布契约

每个新实验由宿主分配新 `mujoco-<UUID>`，并将该身份传给本轮隔离 worker。第一段真实执行参考请求，保存 `frames.json`；它不是 Mock、旧会话重标或成功示范。随后一次性写出 manifest、打包 ZIP，校验、fsync 后原子替换发布指针，才释放同一实验内预定的测量段。两个阶段均保留原结果和完整逐步轨迹，失败不会增加执行次数。

`frames.json` 固定记录本轮 **cycle 0 的实际参考采集**；测量段的逐步状态保存在本轮 `physics/trajectory.jsonl`。不能把 ZIP 中参考帧说成测量段的全部轨迹。这样既有真实可播放帧，又能在测量期间保持 manifest 和 ZIP 不变。

- `/health.json`、`/manifest.json`、`/state.json`、`/viewer.zip` 保持可用，JSON schema=1，MuJoCo=3.2.3。
- 模型 SHA、ZIP 内/HTTP manifest、参考帧和当前状态的 run_id 都在发布前验证。manifest 在已发布会话内按字节稳定。
- 每个 HTTP 请求只使用一次选定的完整发布代；不同请求之间可能恰逢切换，所以返回 `X-Run-ID` 和会话 `ETag`。桥接器应继续核对身份，或带上该标签作为 `If-Match`；旧会话条件会得到 412，应重新获取 manifest，不得篡改旧 run_id。
- 未准备好的新代不发布，保留上一个完整代；没有任何完整代时返回 503。写请求返回 405，没有额外控制路由。
- 结束后 `/state.json` 保持最后真实状态，标为 `finished_mj_step`，health 中 `physics_active=false`。参考完成后的封包等待标为 `between_live_cycles`。不播放伪造直播。

## 每轮产物

```text
round_00/
  results.json                   原结果、阶段指标、隔离审计、来源和状态
  events.jsonl                   按真实单调时戳合并的宿主/worker事件
  events.orchestrator.jsonl       宿主原事件
  analysis_summary.md            确定性结果摘要，不自动决定修复或重试
  physics/
    trajectory.jsonl             每次实际mj_step后的完整积分状态与该步耗时
    original_response_00.json    原后端参考段响应
    original_response_01.json    原后端测量段响应
    execution_00.json            分段指标
    execution_01.json
    events.worker.jsonl          worker原事件
    worker_results.json         正常结束时的worker结果
    isolation_result.json       内核隔离、导入和源码审计
    scene/manifest.json
    scene/frames.json
    latest.json
  package/viewer.zip
  package/publication.json
```

超时/中断时原始响应可能不存在，轨迹也可能为空或仅有片段；明确保留 `timeout`/`interrupted`，不填造物理结果。`status=completed` 只表示这一轮采集和收集流程完成，不表示 `simulation_ok` 或 `lift_success` 为真。

## 性能定义与基线

物理步 p50/p95 直接统计包围原 `mj_step` 的 wall-clock 时间。physics-only RTF 为真实累计仿真时间增量除以这些调用的 wall-clock 总时间，**不使用 Windows 显示 Hz**。

控制器时间是 `_set_arm_qpos`、`_command_arm_joint_positions`、`_apply_velocity_consistent_arm_reference` 的嵌套去重包围耗时，含其运动学更新和少量计时包装；其余后端耗时单列，含 IK、碰撞/接触判定和少量阶段记录。采样状态、JSON 序列化、轨迹/实时状态写入、节拍 sleep 逐项计量。JSON/发布 IO 表示记录调用的耗时，不能当作磁盘持久化介质的纯吞吐基准。

宿主打包/发布/显示准备等待与 worker 发布屏障等待单列；屏障等待涵盖宿主这些工作，**不能重复相加**。末帧观察与初始化也单列，不混入 physics-only RTF。

实际 `baseline_r1` 测量段（每个 case 先运行一次真实参考段）：

| 已有case | mj_step次数 | p50 μs | p95 μs | physics-only RTF | 控制器 s | 其余后端 s | JSON s | 发布IO s | 节拍等待 s |
|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| 0 | 1713 | 33.447 | 55.503 | 53.898 | 0.218962 | 1.912859 | 0.125654 | 0.122877 | 1.104206 |
| 1 | 1719 | 36.852 | 65.909 | 49.085 | 0.234102 | 2.154802 | 0.130534 | 0.130384 | 1.024074 |

两个测量段实际累计物理步进耗时分别为 0.063565s / 0.070041s；后端整段为 3.578501s / 3.777939s。每轮另有约 5.016s 显示准备等待，宿主打包 0.780s / 0.920s、发布 0.350s / 0.290s；worker 屏障等待约 6.233s / 6.239s。两轮完整宿主耗时 18.936s / 18.536s，隔离进程峰值 RSS 645208 / 645328 KiB。

两轮都保留 `MUJOCO_CONTACT_FAILED`、`lift_success=false`。两段合计保存 3426 / 3438 行真实原始轨迹。这些是本 VM 上的单次基线，不是长期性能保证。主要耗时目前在 `mj_step` 以外，纯物理 RTF 不能冒充整个任务 RTF。

## 已执行验证及未通过记录

- 11 项 pytest 契约/Mock 检查通过，覆盖轮数边界、默认只读、身份/哈希/路径拒绝、原子切换和超时收集；这 11 项不计为真实物理测试。
- 真实 `baseline_r1` 两轮完成，参考和测量的原结果分别保留。时耗分区之和与后端 wall time 一致，原始轨迹行数/步耗时与指标一致。
- 首次 HTTP 观察启动晚，只看到最后 finished 状态，`http_live_baseline_r1.json` 保留为未通过的观察记录。随后预先启动观察器，固定执行两轮协议验证 `baseline_r2`，观察到两个新 run_id 各 32 / 30 个不同序号，包含 reference等待/live/finished；manifest 稳定、ZIP一致，旧身份 If-Match 返回412。不是因为物理失败增加的抓取重试。
- 实际 0.3 秒 worker 超时测试保存 `timeout`、零条物理状态和未知物理结果，并停止剩余轮次。
- 实际主动停止测试在约 1.041 秒内收尾，保存 `interrupted` 和原参考结果，不执行后续轮次。
- 旧显示入口兼容检查最初发现重构后 `files` 局部变量遗漏，记录在 `legacy_capture_check_r1`。仅修正为 manifest 中的同一模型 SHA 后，`legacy_capture_check_r2` 通过，原 1713 次步进/失败结果保持。新采集轨迹与旧 r3 的 101 个对应积分状态逐值完全相等。
- 使用原完整 CAD 与50mm夹爪；机械臂参考仍由原后端给定，物体/夹指真实接触。没有完成完整任务状态机、MoveIt与虚拟关节反馈的端到端抓取验收，没有实机成功声明；Windows渲染不由本次Ubuntu测试替代。

## 启动与停止一轮

当前只读显示服务已启动；实验批次已经结束，没有无限演示或自动重试。后续显式运行一轮：

```bash
cd /home/zhuyupei/alicia_wa_full/.worktrees/protocol-v3-upgrade
experiment_root='/home/zhuyupei/ssd_data/实验记录/Robot-Controller/maintenance/simulation_automation_20261104_r1'
experiment_tag="$(date -u +%Y%m%dT%H%M%SZ)"
systemd-run --user --unit="simulation-experiment-$experiment_tag" \
  --working-directory="$PWD" --property=Nice=10 --property=KillMode=mixed \
  --property=TimeoutStopSec=45 --property=Restart=no \
  --property="StandardOutput=append:$experiment_root/experiment_$experiment_tag.log" \
  --property="StandardError=append:$experiment_root/experiment_$experiment_tag.log" \
  /usr/bin/python3 -B -m simulation_validation.experiment_runner run \
  --output "$experiment_root/run_$experiment_tag" \
  --source-manifest "$experiment_root/source_manifest_r2.json" \
  --publication-root "$experiment_root" \
  --publication-pointer "$experiment_root/serving/current.json" \
  --cases 0 --measurements 1 --timeout-sec 120 --display-grace-sec 5 --pace
```

将 `run` 改为 `plan` 并直接运行 Python 命令可只读查看计划。输入案例只允许现有 fixture 0/1/2；新实验必须使用新输出目录，源码变化会被来源核验拒绝，不能修改旧清单绕过。

只停止上述一轮（不关闭显示服务）：

```bash
systemctl --user stop "simulation-experiment-$experiment_tag.service"
```

只停止当前显示服务：

```bash
systemctl --user stop simulation-auto-display-20261104-r1.service
```

如需重新启动显示服务，先确认旧显示 unit 已停止，随后用新目录启动（不启动任何物理实验）：

```bash
display_tag="$(date -u +%Y%m%dT%H%M%SZ)"
systemd-run --user --unit="simulation-auto-display-$display_tag" \
  --working-directory="$PWD" --property=Nice=10 --property=KillMode=mixed \
  --property=TimeoutStopSec=15 --property=Restart=no \
  --property="StandardOutput=append:$experiment_root/display_$display_tag.log" \
  --property="StandardError=append:$experiment_root/display_$display_tag.log" \
  /usr/bin/python3 -B -m simulation_validation.display_service run \
  --output "$experiment_root/display_$display_tag" \
  --publication-root "$experiment_root" \
  --publication-pointer "$experiment_root/serving/current.json" \
  --listen 192.168.26.129 --port 8766
```

显示服务无自动实验功能，后台保留 GET 不等于实验仍在计算。服务可停止而结果文件继续保留在 SSD；不上传 GitHub。
