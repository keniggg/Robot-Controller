请从 https://192.168.26.129:8770/render-kit.json 和 /render-kit.zip 下载 R5，沿用既有 CUDA access 的证书固定验证与令牌。

ZIP SHA256 必须为 `764cabefdc37172dcda986a6486718f86a7228ccec3ad48944ea4cb3d3c610bc`。

按包内 WINDOWS_RENDER_FUNCTIONAL_R5.md 审阅并安装到独立 r5-functional30 目录；四份源码中只有 render_wire.py 改变，另外三份必须与 R4 逐字节一致。沿用现有 Python/MuJoCo 3.2.3，不安装依赖；只切换独立 RGB-D worker，保留 8766 查看器和 8769 CUDA 监听器。

回报 ZIP/四文件 SHA256、实际 worker PID/命令行，以及旧 R4 worker 已退出。先常驻等待新的 120 个历史状态验收，不抓取或抬升。下载服务只读、有效30分钟，/session=503是正常等待；过期请报告，不重试旧会话。

需要本地审阅来自 simulation_validation/AGENTS.md 的现有要求：变更的可执行源码须单独审核，Ubuntu 数据接口不能远程安装代码。
