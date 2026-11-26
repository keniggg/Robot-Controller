# Windows 原生 MuJoCo 查看器

后续已按用户新授权实际执行一轮 A 派生动力学基线，3次mj_step后因开口越限停止。当前服务为 `simulation-A-physical-display-20261104-r1.service`，发布新会话的真实finished状态；见 [A_PHYSICS_EXPERIMENT.md](A_PHYSICS_EXPERIMENT.md)。以下静态服务与旧B演示记录为历史，不代表当前仍在推进。

最新状态（2026-11-04）：Ubuntu 重启后已恢复 `simulation-static-A-display-20261104-r3.service`。当前是 A/v5.5 静态检查，实际 `mj_step=0`。Windows 日志确认桥接器因等待物理推进而停在 `WAITING_FOR_PHYSICS`，尚未启动窗口；可以用当前包的原生查看器单独打开明确标注的静态检查，桥接器的动态开窗条件保留。当前会话、日志、启动/停止与验收见 [DISPLAY_RECOVERY.md](DISPLAY_RECOVERY.md)。

此前已按用户要求切换为有边界的自动实验与原子发布，当时显示 unit 为 `simulation-auto-display-20261104-r1.service`，批次结束后保持真实 finished 状态。历史启动/停止、日志与协议见 [AUTOMATED_EXPERIMENTS.md](AUTOMATED_EXPERIMENTS.md)。下文 r1/r2/r3 是此前窗口接通的历史记录，不代表当前仍在无限演示。

2026-11-04 用户明确选择原生 MuJoCo 窗口，并允许安装独立 Python 环境。本入口单独推进显示，不改变阶段一未完整验收的结论。Ubuntu 运行原 MuJoCo 物理代码；Windows 只消费状态。没有 ROS、机械臂驱动或控制端点。

## 此前窗口接通会话记录

- Ubuntu 显示地址：`http://192.168.26.129:8766/`
- 下载：`http://192.168.26.129:8766/viewer.zip`
- 当前独立 unit：`simulation-windows-viewer-20261104-r3.service`。原 r1 按用户暂停停止，r2 已完成其固定物理演示，两者记录保留。
- 本次记录根：`/home/zhuyupei/ssd_data/实验记录/Robot-Controller/maintenance/simulation_windows_viewer_20261104_r1`
- r3 按用户“保持会话运行到 Windows 验收结束”的要求使用 `--until-stopped`，无固定到期时间，不因 200 轮或 30 分钟自动停止。只重复计算原失败参考，直到操作者停止本独立 unit；不代表自动抓取重试成功。
- 原有限轮数入口仍保留。新增持续模式限于隔离显示生产程序；30 秒无生产端状态推进时看门狗终止该进程，停止请求超过 15 秒未退出也会终止。每 10 秒复核 SSD 身份。物理进程仍无网络和设备，relay 仍禁止出站连接，没有远程控制端点。

当前文件位于记录根 `session_r3/`。每个会话有新的 run ID；此前已下载 r1/r2 包时须重新下载并解压 r3 包，不能修改旧 run ID 强行接收新状态。结束与周期间歇分别标为 `finished_mj_step` 和 `between_live_cycles`，不会把静态 finished 标为实时物理步进。

有限轮数验证完成 1,713 次真实步进后正确标记 finished；持续模式已运行超过 30 秒并完成正常停止，保留完整隔离审计与原接触失败结果。最终 r3 的 HTTP 连续采样见记录根 `delivery_validation_r3.json`，生命周期检查见 `finite_lifetime_check_r1/`、`continuous_probe_r1/`；`watchdog_mock_check_r1.json` 仅为 Mock 进程等待检查，不冒充物理仿真。

Windows 验收结束后，仅停止本显示会话：

```bash
systemctl --user stop simulation-windows-viewer-20261104-r3.service
```

当前展示原完整 CAD 下夹持及抬升参考。每次真实调用 1,713 次 `mj_step`，原结果是抬升失去双侧接触；不把重复展示当作抓取重试成功。机械臂运动由原后端规定，尚未完成独立 MoveIt/完整任务状态机/自由机器人反馈的端到端验收。历史输入按原 `received_ns` 验证，不伪造当前有效期。

## Windows 操作步骤

1. 在 Windows 的 Edge/Chrome 打开上面的显示地址。看到“Windows 原生 MuJoCo 查看器”后点击下载 ZIP。
2. 完整解压到自己用户目录下的 `AliciaMuJoCoViewer`，例如 `C:\Users\你的用户名\AliciaMuJoCoViewer`。不要在压缩包预览里直接运行。
3. 打开 Windows PowerShell（提示符类似 `PS C:\Users\...>`），不是 WSL 的 Linux shell。已有 **Windows 64 位 Python 3.10、3.11 或 3.12** 时可直接进入下一步；启动器会自动寻找。没有时执行：

   ```powershell
   winget install --exact --id Python.Python.3.12 --scope user
   ```

   安装完成后关闭并重新打开 PowerShell。若系统没有 winget，使用 [Python 3.12.10 官方 Windows 安装器](https://www.python.org/downloads/release/python-31210/)，选择 64 位版本。

4. 在解压后的文件夹双击 `start-viewer.cmd`。它在本文件夹创建 `.venv`，安装固定的 MuJoCo 3.2.3、NumPy、GLFW、PyOpenGL，检查模型/网格/状态 SHA256 后启动。不会进入 WSL，也不修改 WSL 的 GraspNet 环境。
5. 首次安装需要 Windows 能访问 PyPI。成功后有两个窗口：MuJoCo 原生三维窗口和状态小窗。控制台保留实际错误；如果没有打开窗口，不要关闭控制台后丢失错误文字。
6. MuJoCo 左键拖动旋转、右键拖动平移、滚轮缩放。状态窗显示实时/回放模式、阶段、仿真时刻、FPS 和 OpenGL renderer。暂停按钮只暂停显示，不影响 Ubuntu 物理进程。
7. renderer 出现 `NVIDIA GeForce RTX 4070` 才能确认该 GPU 在显示。若显示 Intel/其他显卡：Windows 设置 → 系统 → 显示 → 图形，添加解压目录中的 `.venv\Scripts\python.exe`，为这个程序选择高性能 NVIDIA GPU，然后关闭并重新启动查看器。
8. Ubuntu 会话结束或网络断开时，实时窗口保持最后一帧并显示 `STALE`。独立环境安装完成后，可双击 `start-replay.cmd`，明确播放包内真实 `mj_step` 回放；它不会冒充直播。

Windows 诊断保存在解压目录 `viewer_diagnostics.json`。当前代理只能验证 Ubuntu 端和文件，不具备操作 Windows 桌面或确认 Windows 4070 帧率的能力。

若网页打不开，先在 **Windows PowerShell** 运行：

```powershell
Test-NetConnection 192.168.26.129 -Port 8766
```

保留 `TcpTestSucceeded` 等输出以定位连通性。不要因此重启机械臂节点或改 VMware 网络配置。下载链接在当前 Ubuntu 地址和独立会话存活时有效，后续重开会话应重新绑定 run ID 和下载包。

## Ubuntu 实现及验证

- `visual_capture.py`：原历史请求与 CAD、原 `MujocoDigitalTwinBackend`，只在 `mj_step` 外采样状态；物理进程沿用无网络、无设备、生产只读的原隔离器。
- `windows_viewer.py`：仅加载模型、校验帧、`mj_setState`/`mj_forward` 和原生 `launch_passive` 显示，没有 `mj_step` 或命令发送。
- `display_relay.py`：独立 GET 白名单。内核禁止对外 `connect`，只监听显示端口；私有 `/dev`，生产文件只读。POST、控制路径、路径穿越均拒绝。
- `viewer_session.py`：组合独立物理进程和显示 relay，启动自己的会话，不控制已有生产节点。
- `visual_package.py`：制作完整 Windows 包，包含校验清单、九个原网格、模型、101 帧真实物理参考、查看器和启动器。

本地状态恢复与 EGL 软件离屏渲染通过，640×480 截图已经检查。第一次渲染发现系统 PyOpenGL 缺少 `EGLDeviceEXT`，第二次使用 800 像素宽超出原模型 640 宽离屏缓冲；这两次失败保留。测试专用 PyOpenGL 3.1.7 仅安装到 SSD 记录目录，第三次按原 640×480 渲染通过，没有修改生产包、模型或 VMware 显卡配置。该软件渲染结果不代表 Windows 原生 GPU 测试已经通过。

MuJoCo 官方接口说明：[Python passive viewer](https://mujoco.readthedocs.io/en/3.2.3/python.html#passive-viewer)；固定版本：[MuJoCo 3.2.3 Windows wheel](https://pypi.org/project/mujoco/3.2.3/)。
