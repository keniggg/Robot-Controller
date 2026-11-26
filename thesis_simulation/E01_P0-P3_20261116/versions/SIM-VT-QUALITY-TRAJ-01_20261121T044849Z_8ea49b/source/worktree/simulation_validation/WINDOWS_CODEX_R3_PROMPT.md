# 交给 Windows Codex 的提示词

请审阅并切换独立 MuJoCo RGB-D 渲染 worker 到 R3 像素中心候选版，先常驻等待 Ubuntu 的 120 个历史状态验收，不运行物理抓取或抬升。

从 `https://192.168.26.129:8770/render-kit.json` 和 `https://192.168.26.129:8770/render-kit.zip` 下载，沿用现有 CUDA access 文件的证书固定验证与令牌，不输出凭据。ZIP SHA256 必须为：

`2860aca9251c52f4e6c49eb84266480e0e3f2b35dac05ad8a8794b794e19cb50`

请按包内 `WINDOWS_RENDER_PIXEL_CENTER_R3.md` 审阅四份源码与 `pixel-center-r3.patch`。仅 `windows_render_worker.py` 相对已安装 R2 改变；它创建独立的单采样深度帧缓冲，并立即恢复模型的 visual 参数。RGB 渲染、相机内参、场景文件、物理参数、源状态、时戳、无损编码及零步进规则保留。不是通过平移图像或修改标定来消除误差。

四份 SHA256 必须为：

```text
windows_render_worker.py d4f4cf1f12aa5fcddfcee9f33e049863adfadfd2c0a5781f1c24ab3d641d0a2d
render_wire.py f20408d44ad09b6cc662ef778f46e3ede268de60078a1f24fbefac3540afbaae
render_state.py bd1676668fe9cdf2c5f1e93dfd9a4cd789f3dcaf6c60411ec1b6721532a08910
gpu_wire.py f3dbce43aff4dfe2b7e8474e33634d70e211d92626513b19bffbcb2fa908ac48
```

安装到独立 `E:\Mujoco\GpuRgbdRenderer\r3-pixel-center`，沿用现有 `E:\Mujoco\AutoExperimentBridge\.venv\Scripts\python.exe` 与 MuJoCo 3.2.3，不安装依赖、不更改驱动或 WSL。只在确认旧 R2 独立 RGB-D worker 处于等待后，优雅停止它及专属重启启动器，再使用 `runtime-r3`、`STOP-R3` 常驻启动 R3。按实际命令行核对进程，不按旧 PID 盲停。保留 8766 查看器和 8769 CUDA 监听器。

回报实际四文件 SHA256、新 worker PID/命令行、Python 路径、旧独立 worker 已退出，以及查看器/CUDA 仍运行。此时 `/session` 返回 503 是只读交付期间的正常等待。不得复用历史失败或完成会话，也不得将安装成功写成 GPU 历史帧或完整任务通过。

下载服务有有限有效期；若已过期，报告并让 Ubuntu 开启新的只读交付，不绕过证书验证或下载校验。
