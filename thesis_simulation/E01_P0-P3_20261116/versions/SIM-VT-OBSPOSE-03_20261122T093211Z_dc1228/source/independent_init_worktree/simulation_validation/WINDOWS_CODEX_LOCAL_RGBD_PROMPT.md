# Windows Codex 执行内容：本地虚拟 RGB-D 显示升级

将下列内容完整交给 Windows 上的 Codex。它是一次明确授权的查看器软件升级；实验场景 ZIP 仍只作为数据读取。

```text
请直接完成 Windows 原生 MuJoCo 查看器升级、验证和桥接器恢复，不要只给操作建议，也不要要求我手动搬运 ZIP。先阅读现有代码，保留备份并只改本任务相关文件。

项目背景：Ubuntu 的 Robot-Controller 隔离环境负责 MuJoCo 3.2.3 的真实 mj_step、任务算法和算法需要的 RGB-D 采样。Windows 的 RTX 4070 负责显示。此次升级让 Windows 从 Ubuntu 收到的真实状态、本轮已校验模型和固定腕部相机 unknown_rgbd，本地渲染 RGB 与米制深度，显示在含关节读数、任务阶段和补充观察决策的统一面板中。Windows 图像不回传给算法，不参与控制。

现有目录：E:\Mujoco\AutoExperimentBridge
桥接器入口：E:\Mujoco\AutoExperimentBridge\start-bridge.cmd
Ubuntu 源地址：http://192.168.26.129:8766

1. 先检查 start-bridge.cmd、实际桥接器配置和启动代码、现有 Windows Python 环境、受信任查看器路径、runtime\bridge_status.json 和最新日志。区分历史状态与当前进程。不要假定查看器与 scene 在同一目录。不要碰 WSL、VMware 配置、其他 GPU 服务或电子皮肤任务。

2. 下载独立软件升级包并验证：
   http://192.168.26.129:8766/viewer-upgrade.json
   http://192.168.26.129:8766/viewer-upgrade.zip
   release：windows-local-rgbd-20261105-r1
   ZIP SHA256：56099a196841f8805deca1a265db2f45b46166399e28ec360cc0c654e4c7a387
   升级 JSON SHA256：4008e1a1cb2f14f357e3c5dda1fb4f82cf1b460345c55aa58682d618ad89502c
   ZIP 必须恰好包含 windows_viewer.py、viewer_panel.py、monitor_contract.py、local_rgbd.py 四个根目录文件，逐个核对升级 JSON 中的 SHA256。任何哈希、路径或文件清单不符就停止安装并保留证据。先审阅四个文件再安装。此次授权只针对该固定哈希的软件升级，不允许桥接器自动执行实验 /viewer.zip 内的 Python、CMD 或 PS1。

3. 在 E:\Mujoco\AutoExperimentBridge 下建立带时间戳的备份和验收目录，备份实际查看器、启动脚本和需修改的配置。将四个文件一起安装到独立目录，例如 viewer-local-rgbd。复用现有独立 Windows Python 环境，保持 mujoco==3.2.3，核对 numpy、glfw、PyOpenGL、Pillow 和 tkinter。若确有依赖缺失，仅在该查看器专用环境中补齐并记录，不升级 MuJoCo，不改全局 Python 或 WSL 环境。

4. 只做必要的查看器启动适配。桥接器必须继续为每次新会话自动下载、校验和选择当前 scene，并把该实际目录通过 --scene 传给新查看器，不能写死某次 run_id，也不能因升级目录中没有 scene 而加载失败。期望启动形式如下；请自行发现并填入真实路径：
   <现有 Windows python.exe> <安装目录>\windows_viewer.py --scene <桥接器当前已校验的 scene 目录> --source http://192.168.26.129:8766 --rgbd-mode local --rgbd-hz 20
   保留会话切换、模型和资产哈希校验、旧查看器退出以及 WAITING_FOR_PHYSICS 门控。不修改模型、相机标定、物理参数、状态或成功判据。不要为了开窗把 finished 状态改成 live。

5. 先执行有限验证并保存完整输出：
   <python.exe> <安装目录>\windows_viewer.py --scene <已校验 scene> --check-only
   <python.exe> <安装目录>\windows_viewer.py --scene <已校验 scene> --render-check-only
   第二条使用真实记录状态做有限渲染，无物理步进，不代表正在运行抓取。必要时先 GET /state.json 保存为独立验收文件，确认 run_id、model_sha256、state_spec 对应同一 scene 后，再附加 --state-json <文件路径> 检查最近状态；不能改写 scene 中已发布的文件。
   核验 RGB 与米制深度来自 unknown_rgbd，相机随腕部固定安装，深度色标固定 0.10–1.50 米、无效像素为黑色。记录有效深度比例及范围。Ubuntu 的 VMware SVGA3D 曾产生全无效深度，同一状态在 llvmpipe 渲染得到有效深度，因此不能把“窗口出现”或“图像全黑”算成深度验收成功。若发现全无效，保存实际渲染器、错误和深度统计；不要伪造图像或调整相机来遮掩问题。

6. 只重启本桥接器及它拥有的查看器进程，使用现有 start-bridge.cmd。不要结束所有 Python 进程。检查原生场景窗口和统一面板，面板应有 RGB、深度、6 个机械臂关节和 2 个夹指读数、任务阶段及源算法的初始视角/补充观察判断；无判断时显示未评估，不能根据画面自行宣称已可抓取。

7. 从新版查看器所在目录的 viewer_diagnostics.json 检查 local_rgbd.actual_renderer，确认实际离屏相机渲染器是否为 RTX 4070；不能只引用桌面显卡名称或主场景窗口 FPS。需要时只调整本查看器应用的 GPU 选择。记录 local_rgbd_error、rendered_distinct_states、render_p50_ms、render_p95_ms、source_sequence、source_simulation_time_sec。20 Hz 是目标，必须报告实测的新图像速率；物理性能、3D 显示 FPS 与 RGB-D 速率分别报告。Windows 不得调用 mj_step、mj_step1、mj_step2 或其他积分函数，不发送控制命令，不向算法发送图像。

8. Ubuntu 交付检查时的物理实验已因 FINGER_MIMIC_RESIDUAL 停止，状态是 finished_mj_step，完整抓取未通过。这不是 Windows 故障。请先以有限渲染验证安装，保留末帧或等待新物理状态；不要绕过 WAITING_FOR_PHYSICS。最多等待 60 秒检查新会话；若仍无真实推进，报告“软件升级完成；动态显示验收待 Ubuntu 新实验”，保留桥接器运行。若收到真实推进，再连续采样至少 5 秒，核对新 sequence、simulation_time_sec、RGB-D、关节和任务信息同步。相同状态重复刷新不算新帧。不得把记录回放标为实时。

9. 最后返回：实际修改文件、备份和回滚命令、Python 路径和版本、实际执行命令、检查输出、当前 run_id 和 mode、桥接器与查看器进程状态、实际 GPU、RGB-D 有效深度与性能数据、日志/诊断文件路径及未完成项。如失败，保存具体错误，不无限重试，也不要求我重新手动下载场景 ZIP。
```
