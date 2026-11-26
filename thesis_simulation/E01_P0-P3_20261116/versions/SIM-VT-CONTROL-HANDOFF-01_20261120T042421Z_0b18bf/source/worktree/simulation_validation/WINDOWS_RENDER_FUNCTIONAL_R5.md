# Windows R5 功能链路渲染候选：本地审阅与切换

本包仅用于独立 MuJoCo 仿真。相对已审阅的 R4，四份 Python 源码中只有 `render_wire.py` 改变；`windows_render_worker.py`、`render_state.py`、`gpu_wire.py` 必须逐字节一致。准确四文件 SHA256 在 `reviewed_files.json` 与下载描述符内，ZIP SHA256 由 Ubuntu 提供。

## 审阅范围

- 默认仍为首帧 120 秒、后续帧 2 秒；既有 `source_time_functional_4s_v1` 保持 4 秒。
- 新会话必须显式声明 `complete_closure_task`、`physics` 时钟以及 `source_time_functional_30s_v1`，才接受后续帧最多 30 秒。30 秒是本次功能验证的有限资源预算，不是实测性能保证，也不代表 15 Hz 或实时性能通过。
- 五秒网络 I/O 超时、1800 秒会话寿命、每帧原始捕获起点和期限、单帧所有权、无失败帧重试均保留。Ubuntu 对新政策的非空 `/next` 帧领取响应显式关闭连接；原 worker 提交 `/result` 时使用新建的证书固定验证 TLS 连接。这不是重新领取或重交旧帧，Windows worker 源码没有改变。
- RGB、像素中心深度、相机标定、无损编码、模型与物理参数、状态还原和零物理步进规则保持。

## 本地操作

1. 沿用现有 CUDA access 的证书固定验证与令牌下载 `https://192.168.26.129:8770/render-kit.json` 和 `/render-kit.zip`。先核对 Ubuntu 给出的 ZIP SHA256；不符则停止，不自行替换校验值。
2. 核对四文件 SHA256，审阅唯一 `render_wire.py.patch` 和本文。安装到独立目录 `E:\Mujoco\GpuRgbdRenderer\r5-functional30`，保留 R4 源码、运行目录及旧会话。沿用现有原生 Python/MuJoCo 3.2.3，不安装依赖、不改源码。
3. 完成本地无副作用语法/导入及默认计划检查，再仅优雅退出旧 R4 独立 RGB-D worker。8766 查看器与 8769 CUDA 监听器保持运行。
4. 使用现有查看器虚拟环境启动：

```powershell
& 'E:\Mujoco\AutoExperimentBridge\.venv\Scripts\python.exe' -B -s 'E:\Mujoco\GpuRgbdRenderer\r5-functional30\windows_render_worker.py' --run --watch --access 'E:\Mujoco\GpuInferenceService\access.json' --output 'E:\Mujoco\GpuRgbdRenderer\runtime-r5' --stop-file 'E:\Mujoco\GpuRgbdRenderer\STOP-R5'
```

5. 回报 ZIP SHA256、四份文件 SHA256、实际 worker PID 与完整命令行、旧 R4 独立 worker 已退出，以及查看器/CUDA 是否保持原 PID。不要回传 access 的令牌。

下载服务只读，限时 30 分钟；`/session=503` 表示等待，不据此创建或重试会话。服务过期时报告状态，由 Ubuntu 新建有限交付。

本地审阅后，先等待 Ubuntu 新建一次 120 个历史状态验收。该验收仍用默认首帧 120 秒/后续 2 秒，不开启 30 秒政策；新来源绑定需要真实 Windows GPU 成像结果，不能把 R4 历史资格重标为 R5。随后才进入另行冻结的新完整补视至双侧受力闭合任务。本次不运行真机或抬升，不宣称实时性能通过。
