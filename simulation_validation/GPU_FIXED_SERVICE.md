# 固定仿真 CUDA 入口

用户要求像显示服务一样复用固定入口。固定地址仍为 `https://192.168.26.129:8769`；只用于独立仿真数据，不改 8766 显示、原 WSL 环境、生产部署或电子皮肤任务。

`gpu_session_service.py` 管理本任务的两个固定 systemd user 单元，首次创建当前用户私有的固定 TLS 身份。`start` 仍创建新的实验数据身份，避免旧请求或结果混用。活动批次可以承载多轮实验，不必每轮重新启动。每批仍限 1800 秒 / 32 请求；结束后由当前 Codex 审阅结果，再明确启动下一批，不自动反复运行。

Windows `gpu_windows_watch.py` 是一次安装、常驻等待的固定监听器。它只从既定 TLS 地址读取描述和状态，接受新的会话数据；所有执行代码必须与本地已审核安装的字节完全相同。代码、原 CUDA 扩展、模型或运行时身份变化时停止等待重新审阅。没有新的合格批次时不启动推理，不占用 GPU 计算。每批意图先落盘，同一批失败不重试。Windows 和 WSL 不执行物理步进。

Ubuntu 默认命令只打印计划，示例中的路径须使用本次真实冻结版本和新输出目录：

```bash
cd /home/zhuyupei/alicia_wa_full/.worktrees/protocol-v3-upgrade
python3 -B -m simulation_validation.gpu_session_service status
python3 -B -m simulation_validation.gpu_session_service stop

SIM_MAINTENANCE='/home/zhuyupei/ssd_data/实验记录/Robot-Controller/maintenance'
SIM_SOURCE="$SIM_MAINTENANCE/simulation_cuda_resume_20261108T052243Z/source_manifest_r241b.json"
SIM_LINK="$SIM_MAINTENANCE/simulation_cuda_service/activation_$(date -u +%Y%m%dT%H%M%SZ)"
python3 -B -m simulation_validation.gpu_session_service start \
  --output "$SIM_LINK" --source-manifest "$SIM_SOURCE" \
  --base-kit "$SIM_MAINTENANCE/simulation_full_supplement_20261107T045442Z/wsl_gpu_probe_r210/kit" \
  --sensor "$SIM_MAINTENANCE/simulation_supplement_resume_20261107T023253Z/production_graph_r184/physics/public_sensor_stream/frame_000030" \
  --scene-manifest "$SIM_MAINTENANCE/simulation_supplement_resume_20261107T023253Z/production_graph_r184/physics/scene/manifest.json" \
  --lifetime-sec 1800
```

停止仅作用于命令行及会话路径均匹配的本任务单元；不按进程名终止 Python/WSL。私有连接材料在 SSD 的 `maintenance/simulation_cuda_service/access/`；不放入 GitHub、公共日志或模型 ZIP。凭据保持固定，证书有效期一年；更新身份时必须明确更新 Windows 信任。

Windows 的安装和固定启动/停止指令在本轮私有 `link_r229/handoff/windows_codex_prompt.md`。启动脚本只调用经审核的本地 `gpu_windows_watch.py`；停止脚本只写本监听器 `runtime/stop.flag`。保留 `runtime/attempted/`，避免重新执行已结束批次；优雅退出可能等待原单次推理时限和收尾，最长约 130 秒。

验收分层：本轮 Ubuntu 上 56 个构造输入软件检查通过（不代表 CUDA/物理抓取），另有 5 个停服状态检查通过，防止旧 ready 文件把已退出服务误报在线。实际服务启动、拒绝重复启动、停止及相同 TLS 身份重新启动通过。Windows 两批真实 worker 注册和原客户端 CUDA 往返结果均已收到，第二批复用了相同 TLS 身份和四个已审核脚本，接入后由 Ubuntu 自动执行一次历史帧通信检查；Windows 本地进程/窗口细节仍不能由 Ubuntu 代为验收。原 CUDA 扩展/网络的离线资格实验未重跑。

2026-11-08 原任务接入修复：原生产 `_predict_remote` 明确发送 `max_gripper_width_m=0`，网络端不提前按候选预测宽度删除候选，实际 50 mm 夹爪、CAD、余量与轨迹判据由 Ubuntu 原算法核验。旧桥误将网络预筛参数当成物理开口，只接受正值且候选上限为 256。两个原生产方法测试实际复现该拒绝后，桥接器保持原始字节，支持合法零值及原记录的远场上限 300；仍拒绝负值、超过 50 mm 的非零预筛参数、非零容差、非法类型及额外真值字段。发送前失败新增原字节与异常证据，不能再把没有提交到 GPU 的请求混记为推理失败。

升级提示在本轮 `handoff_r237/windows_codex_prompt.md`：无需短期下载入口，精确补丁与三份小型元数据可重建七个文件；Ubuntu 已实际重建并校验。仅 `gpu_wire.py` 的 Windows 执行字节变化，新 SHA256 为 `f3dbce43aff4dfe2b7e8474e33634d70e211d92626513b19bffbcb2fa908ac48`。三个其余执行文件未变。此升级不同于普通启停，之后新实验仍自动发现，不需反复安装。

52 个协议检查及 7 个原物理开口/CAD检查通过（另保留首次测试辅助路径缺失错误）。`link_r237/experiments/original_protocol_task_r239` 已实测当前虚拟 RGB-D → 原生产客户端 → 真实 WSL CUDA → 原协议候选解码：157 原始候选，24 NMS 后，19 碰撞过滤后，返回 12；GPU 推理 61.359 ms、端到端数据通道 214.739 ms。原请求 ID、时间戳、零宽度预筛参数均保留，没有 CPU 回退。该轮几何检查仍拒绝候选，完整任务未通过；网络通过不等于抓取通过。
