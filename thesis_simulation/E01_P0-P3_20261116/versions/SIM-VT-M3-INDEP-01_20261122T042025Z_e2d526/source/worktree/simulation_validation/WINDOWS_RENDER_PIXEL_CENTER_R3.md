# Windows Codex：独立审阅深度像素中心修复 R3

本轮只准备历史帧验收，不启动物理抓取或抬升。保留现有 MuJoCo 3.2.3、Python、驱动、8766 查看器与 8769 CUDA 监听器，不安装依赖。

## 问题与候选修复

R642 对同状态的 120 对已保存 CPU/GPU 图像进行了比对。静止状态的深度差异 p95 约 0.324 mm。R644 用 8 个固定历史状态和预先指定的子像素网格做射线诊断，GPU 深度均与像素中心偏移 (-0.125, +0.375) 像素的位置吻合；该位置的射线误差 p95 为 0.39—0.78 微米。原中心位置约为 0.265—0.301 mm。这是采样位置差异的证据；实际修复效果还须 Windows 验证。

MuJoCo 3.2.3 文档说明：某些后端会忽略分割渲染中的自动多采样禁用，显式 offsamples=0 可关闭离屏多采样：
https://mujoco.readthedocs.io/en/3.2.3/XMLreference.html#visual-quality-offsamples

仅 `windows_render_worker.py` 相对 R2 改变，完整差异在 `pixel-center-r3.patch`。新增独立的深度 Renderer，创建它时暂设 `model.vis.quality.offsamples=0`，随后在 finally 中立即还原原值，并核验其实际帧缓冲 `offSamples==0`。RGB 继续使用原 Renderer。深度不平移、不插值；相机内参、尺寸、标定、场景文件、物理参数、状态与时戳不变。每帧回报 `renderer.depth_sampling`，资源关闭时释放两套 Renderer。

另外三份源码与 R2 逐字节相同：

- render_wire.py：f20408d44ad09b6cc662ef778f46e3ede268de60078a1f24fbefac3540afbaae
- render_state.py：bd1676668fe9cdf2c5f1e93dfd9a4cd789f3dcaf6c60411ec1b6721532a08910
- gpu_wire.py：f3dbce43aff4dfe2b7e8474e33634d70e211d92626513b19bffbcb2fa908ac48

Ubuntu 已通过 6 项构造/帧缓冲检查及 3 帧真实本机软件 OpenGL 对照，编译模型与物理状态字节不变，RGB 完全一致。这不代表 Windows GPU 或完整任务已通过。

## 本地审阅与切换

1. 从 `https://192.168.26.129:8770/render-kit.json` 和 `/render-kit.zip` 下载。沿用 `E:\Mujoco\GpuInferenceService\access.json` 的证书固定验证与令牌，先验签证书再发送令牌，不输出凭据。交付服务仅支持读取，`/session` 返回 503 是正常等待。
2. ZIP SHA256 必须与 Ubuntu 本轮交付消息一致。再核对 `reviewed_files.json` 四个源码哈希；不一致则停止，不自行换校验值。保留 R2 与所有历史结果。
3. 解压至独立目录 `E:\Mujoco\GpuRgbdRenderer\r3-pixel-center`，审阅四文件与补丁。确认无远程命令、设备控制、安装、数据后处理或物理步进；保留原 TLS、来源绑定及失败不重试行为。
4. 使用已有 `E:\Mujoco\AutoExperimentBridge\.venv\Scripts\python.exe` 做不带 `--run` 的计划检查。实际路径有差异时核对已有环境，不新建环境。
5. 核对旧 R2 渲染 worker 的真实命令行与 PID。仅在它等待、无活动会话时，优雅停止该独立 RGB-D worker 及其专属重启启动器。不要按历史 PID 盲停，不影响 8766 查看器、8769 CUDA 监听器或其他进程。
6. 用独立 `runtime-r3` 与 `STOP-R3` 启动并常驻等待。沿用本机已有后台启动方式，不让交互窗口退出带走 worker。

```powershell
$renderPython = 'E:\Mujoco\AutoExperimentBridge\.venv\Scripts\python.exe'
$renderAccess = 'E:\Mujoco\GpuInferenceService\access.json'
$renderRoot = 'E:\Mujoco\GpuRgbdRenderer'
& $renderPython -B -s "$renderRoot\r3-pixel-center\windows_render_worker.py" --access $renderAccess --output "$renderRoot\runtime-r3"
& $renderPython -B -s "$renderRoot\r3-pixel-center\windows_render_worker.py" --run --watch --access $renderAccess --output "$renderRoot\runtime-r3" --stop-file "$renderRoot\STOP-R3"
```

7. 回报四份源码 SHA256、实际 Python 路径、新 worker PID/命令行、旧独立 worker 已退出，以及查看器/CUDA 仍运行。此时只报告审阅、安装与等待，不能宣称历史帧验收成功。

Ubuntu 收到本地审阅回执后创建全新有限会话，先执行固定 120 个历史状态。必须保留源状态/整数时戳、原光学检查、零物理步进，并逐帧检查深度单采样回执和像素中心射线误差。历史帧已完成或已失败的会话都不复用。

66.7 ms 来自 15 Hz 的实时吞吐目标，单独报告；它不是原抓取安全门限。原渲染交付超时及所有运动/感知时效门控不变。只有新的历史状态与成像检查通过后，Ubuntu 才继续准备完整补视至双侧受力闭合任务。
