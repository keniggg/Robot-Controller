# Windows RTX 4070 原生 RGB-D 渲染器：本地审阅与安装

这是独立 MuJoCo 仿真适配器。Ubuntu 的真实物理推进、ROS 原算法、运动检查和源时钟继续保留；Windows 只渲染实际状态副本。现有 8766 常驻查看器、8769 WSL CUDA 推理器不需重装或重启。

当前交付是待 Windows 实测的软件准备版。Ubuntu 的单元测试不能证明 Windows GPU 已接通，更不能证明补视抓取完成。

## 给 Windows Codex 的执行说明

请在 Windows 本地审阅本包，然后使用现有查看器的原生 Python / MuJoCo 3.2.3 环境安装独立 worker。不要更改系统 Python、显卡驱动、WSL、现有查看器或 CUDA 推理进程。不安装新依赖。

1. 从 Ubuntu 给出的 `render-kit.json` 和 `render-kit.zip` 获取惰性源码包；交叉核对交付说明中的 ZIP SHA256，再逐文件核对 `reviewed_files.json`。只解压到新的独立目录，例如 `E:\Mujoco\GpuRgbdRenderer\r1`。本包不会自动下载执行代码。
2. 审阅四个 Python 文件：`windows_render_worker.py`、`render_wire.py`、`render_state.py`、`gpu_wire.py`。确认只访问固定 TLS 数据地址 `192.168.26.129:8770`；没有 shell、驱动操作、包安装、生产端点或机器人命令。场景包只能含经过哈希校验的 MJCF 和本地网格/纹理；不允许插件、include、可执行文件和路径穿越。
3. 复用已经在本机验收的原生查看器 Python。确认该环境已有 MuJoCo 3.2.3、numpy、glfw、PyOpenGL；缺少依赖时报告缺项，不自动改环境。
4. 复用现有仿真 CUDA 客户端私有访问 JSON 中的 `certificate_pem`、`certificate_sha256`、`bearer_token`。不要在聊天或日志输出凭据，不复制服务器私钥。worker 固定使用 8770，忽略旧访问 JSON 的 8769 URL；原 CUDA 文件不修改。
5. 下列变量由 Windows 本地操作者填入已经核验的真实路径。先执行不含 `--run` 的计划检查，再启动常驻等待：

```powershell
# 使用现有查看器 Python 的真实绝对路径与现有 CUDA 客户端访问文件。
$viewerPython = '<现有原生查看器 Python.exe 的绝对路径>'
$existingCudaAccess = '<现有 CUDA 客户端私有访问 JSON 的绝对路径>'
$renderRoot = 'E:\Mujoco\GpuRgbdRenderer'
& $viewerPython -B -s "$renderRoot\r1\windows_render_worker.py" --access $existingCudaAccess --output "$renderRoot\runtime"
& $viewerPython -B -s "$renderRoot\r1\windows_render_worker.py" --run --watch --access $existingCudaAccess --output "$renderRoot\runtime" --stop-file "$renderRoot\STOP"
```

常驻进程只等待由 Ubuntu 明确启动的有限数据会话，每个会话最多 1800 秒、6000 帧。相同会话失败后不自动重试；可执行文件哈希改变则要求新的本地审阅。空等不会被记录成物理推进。停止只需在本机建立上述 STOP 文件；这不停止查看器、CUDA 推理器或任何机械臂进程。

## Windows 首轮验收和回执

Ubuntu 首先提供已封口物理记录中的有限历史状态；这不是新的物理任务。worker 必须实际报告原生 Windows、MuJoCo 3.2.3、NVIDIA RTX 4070 的 OpenGL vendor/renderer/version。不能使用 WSL Mesa、llvmpipe 或 CPU 回退。

核对 `registration.json`、`frames.jsonl`、`results.json`：每帧源会话、模型、状态摘要、采集序号和整数纳秒时戳与请求一致；`physical_steps=0` 且 `blocked_step_attempts=0`。Windows 只允许恢复 Ubuntu 快照到自己的渲染副本并做 `mj_forward`，禁止 `mj_step` / `mj_step1` / `mj_step2`。

Ubuntu 会对返回的 653 × 489 RGB-D 执行原有逐帧射线/光学检查和深度转换，测量 GPU 渲染、压缩及整段往返耗时。图像跨硬件不预设逐像素相同，原光学检查阈值保持不变。原始图像采样为每仿真秒 15 帧；首次场景加载单独计时，不混成稳态速度。

本地安装完成后请回报：实际 Python 路径、已审阅的四文件 SHA256、worker PID、实际 OpenGL 报告及回执文件位置。不要仅凭进程存在宣布 GPU 接通。通过历史帧渲染验收后，Ubuntu 才准备新一轮完整补视任务；完整阶段终点仍为双侧受力闭合，未测试抬升。
