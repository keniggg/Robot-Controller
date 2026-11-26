# Windows 无窗口：重启后的显示服务恢复（2026-11-04）

Ubuntu 的显示服务已恢复。Windows 原生窗口仍未确认打开，不能据此记为显示验收通过。

后续 Windows Codex 的只读诊断已定位无窗口原因：桥接器状态 `WAITING_FOR_PHYSICS`、error为空、source_mode=`static_model_inspection`、sequence/cycle=0、viewer_process_running=false。它按动态开窗条件等待物理推进，当前不是GPU渲染错误。来源为用户转交的 `E:/Mujoco/AutoExperimentBridge/runtime/bridge_status.json` 状态，未由Ubuntu直接读取Windows文件。Windows报告的时间原文保留在 `windows_report_r1.json`，时区未确认，不据此进行跨机延迟计算。

恢复前原地址返回 `ConnectionRefusedError: [Errno 111] Connection refused`；原临时服务 `simulation-static-A-display-20261104-r2.service` 不存在。当前 Ubuntu 启动时间为 2026-11-04 22:22:08（America/Los_Angeles），晚于旧服务启动时间。临时 systemd 单元未跨重启保留。该证据解释本次连接拒绝，不能解释重启前已经发生的 Windows 无窗口。

实际恢复为 `simulation-static-A-display-20261104-r3.service`，只恢复同一份静态发布。未运行新物理实验，因此保留原会话身份、包和记录，不改写为新实验。

| 项目 | 当前值 |
|---|---|
| 服务地址 | `http://192.168.26.129:8766/` |
| run_id | `mujoco-52e0885f9ada4c02bc3637370d7edf99` |
| model_sha256 | `cc2cf099ce36a5e02f6e8d43939f3cb8a1d61c92cf8c9cfba7a7007994ea0c3f` |
| viewer.zip SHA256 | `930af8c6713eb164214e201c8d80462fab226411075bedf938a665fa8e445ed2` |
| 模式 | `static_model_inspection`，`physics_active=false` |
| 时间和步进 | sequence=0、cycle=0、simulation_time_sec=0、mj_step=0 |

`/health.json`、`/manifest.json`、`/state.json`、`/viewer.zip` 均为只读 GET；schema=1、MuJoCo=3.2.3。12 次连续状态采样耗时 5.525 秒，始终是上述静态状态；ZIP、模型、manifest、frames.json、state 身份一致。控制路径 GET 返回404、POST返回405、旧 If-Match 返回412。Windows 若已取得该 SHA256 的包，无需因本次服务恢复重新下载不同包。

恢复后的访问日志加入来源 IP、UTC 时戳及请求状态。客户端 `192.168.26.1` 每约2秒读取 manifest，返回200；观察期间该客户端没有请求 ZIP。该事实证明它能访问 manifest，不能证明客户端已完成包校验或创建原生窗口。200状态请求不逐帧写访问日志，不能用日志中没有 state 请求推断客户端从未请求 state。

## 显示层修复与验证

`display_relay.display_freshness` 修正跨启动周期的时间解释：静态检查的 `state_age_sec=null`，明确标记 `static_snapshot_not_freshness_scored`；文件年龄另行显示。实时模式除生产者单调时钟外，还需文件年龄符合新鲜状态，避免重启后旧计数恰好被新的单调时钟赶上而误报 LIVE。原始状态、真实时戳、sequence 和物理判据均未改写。

新增9项时钟 Mock 测试与既有10项静态显示契约测试合计19项通过，pytest 0.13秒、隔离器墙钟1.345秒。它们不代表真实 mj_step、Windows渲染或抓取测试。显示之外的生产文件未修改，原工作树 diff SHA256 保持 `9737b68fc6456c85c899125140412a2faab51460b4448522b7537d18c1cd2916`。

记录根：`/home/zhuyupei/ssd_data/实验记录/Robot-Controller/maintenance/simulation_display_recovery_20261104_r1`。

- `recovery_context.json`：本次启动、SSD挂载身份和资源检查。
- `service_start.json`：实际启动参数；`display_supervisor.log`：服务启动日志。
- `display_service_r1/stdout.log`：带客户端来源的只读访问日志。
- `http_recovery_validation.json`：接口、身份、采样及拒绝检查实际输出。
- `contracts_r1/`：19项测试、隔离审计和资源耗时。
- `source_manifest_r1.json`：本轮7137项源码及模型绑定来源。

## 启动与停止

服务保持运行至停止、VM关闭或故障；本轮没有设置开机自启，也没有启动任何实验任务。停止命令：

```bash
systemctl --user stop simulation-static-A-display-20261104-r3.service
```

若服务已停或虚拟机又重启，使用新的输出目录恢复只读服务；同一端口不能同时启动两份服务：

```bash
cd /home/zhuyupei/alicia_wa_full/.worktrees/protocol-v3-upgrade
display_records='/home/zhuyupei/ssd_data/实验记录/Robot-Controller/maintenance/simulation_display_recovery_20261104_r1'
publication_root='/home/zhuyupei/ssd_data/实验记录/Robot-Controller/maintenance/simulation_automation_20261104_r1'
python3 -B -m simulation_validation.display_service run \
  --output "$display_records/display_service_new" \
  --publication-root "$publication_root" --publication-pointer "$publication_root/serving/current.json" \
  --listen 192.168.26.129 --port 8766
```

前台恢复用 Ctrl+C 停止。Windows日志已将原因缩小为动态开窗条件：保留该条件，显式使用当前包的 `windows_viewer.py --scene <本次解压目录>/scene --source http://192.168.26.129:8766` 打开静态检查即可独立验收显示。先使用 `--check-only` 核对模型，再记录实际窗口、renderer与日志；具体交接提示词保存在本轮记录根 `WINDOWS_CODEX_STATIC_VIEW.md`。该静态查看器路径已经存在，不修改桥接器或伪造物理推进。Windows实际窗口与GPU仍待执行验收。A的光学模型与夹指坐标映射仍未验收，动态未知物体抓取没有启动。
