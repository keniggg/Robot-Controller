# WSL 原版 CUDA 推理接入准备

用户要求优先使用实际 GPU 与原版 CUDA 点云算子。Ubuntu CPU forward 适配停止接入工作，保留诊断源码和失败记录，不用它代替原版运行验收。

目标分工：Ubuntu 保留 MuJoCo 3.2.3 的真实 `mj_step`、传感采样、原任务状态机及全部检查；现有 Windows WSL 运行独立的仿真 GraspNet CUDA 推理进程；Windows 原生查看器继续仅显示。GPU 推理是新增的独立角色，不把查看器改成控制器，不调用原生产 8000/8001 服务。

## 已核对与实测

- 原项目 `tools/start_graspnet_baseline_server_wsl.sh` 使用 `grasp6d118`、`/usr/local/cuda-11.8`、`cuda:0`、12,000 个采样点；这是启动源码中的设置，不代表本轮 WSL 实例已经验收。
- 检查包使用当前生产 `GraspNetBaselineBackend` 原文件、官方 GraspNet 网络/CUDA 源码和 SHA256 为 `60680087c61cba2b6791614fef1519071e294f6dcaf99b3f581bb95f7c51a868` 的原权重。不包含 CPU 替代算子，不提供训练、ROS、真实设备或 MuJoCo 入口。
- 输入是一帧已经真实生成的 MuJoCo RGB-D，源 run_id `mujoco-591498968f604dd3ab96fab304015a05`，stamp_ns `1794022321984507533`。彩色 653×489×3、深度 653×489；原生产解码函数逐像素、深度、标定和时戳核对一致。它是历史整帧诊断，不是本轮实时任务或原规划请求裁剪，不能用于续签当前计划。
- 初版软件边界检查实际输出 `14 passed in 0.16 seconds`；它们不是 CUDA 实验或抓取次数。随后用户回传 Windows 实测：原版 CUDA 算子和一次网络推理通过，详见下方更新；Ubuntu 尚未收到原始验收文件。
- 当前 Ubuntu 到已知 Windows `192.168.26.1:22` 超时，到历史 WSL `172.23.132.97:22` 被拒绝；SSH 代理无身份。没有查询生产预测端点，没有启用 SSH 或更改网络配置。

## 交付及访问边界

结果根：`/home/zhuyupei/ssd_data/实验记录/Robot-Controller/maintenance/simulation_full_supplement_20261107T045442Z`。

包在 `wsl_gpu_probe_r210/gpu-check.zip`，11,507,448 字节。

- ZIP SHA256：`7325f8d534b141e5bcc99a818858d2d5c37a92f50f50f9df675cbe1004112b32`
- 包内 manifest SHA256：`16e91713a874d8d0c5d09a11b63b791dd4a72255472d08164d35b52b8eed8ad9`
- 当前执行源码冻结：`source_manifest_r211.json`，SHA256 `276311d9c812e0be59cce501c5338975c54a08fcea7ca44bea44fa13743cf2ce`；生产来源未变。

最初无认证局域网下载被自动审批拒绝；没有启动该方案。受限替代已经获批启动：独立 TLS 8768、固定 Windows 来源 `192.168.26.1`、256 位随机 Bearer 令牌、固定证书摘要、最长 30 分钟，只有三个 GET 文件路由，没有控制接口或出站连接。TLS 私钥和令牌在 SSD `gpu_probe_access_r211/` 的 0700/0600 私有目录，未放入源码或 ZIP。实际非 Windows 来源 TLS 连接被拒绝；Windows 正向下载仍需本机执行确认。

服务：`simulation-gpu-probe-delivery-20261106-r211.service`。停止命令：`systemctl --user stop simulation-gpu-probe-delivery-20261106-r211.service`。原 8766 四个 GET 均实际返回 200，原显示场景未改，仍是 `finished_mj_step`。交付服务存活不表示物理推进或 GPU 推理已经开始。

Windows Codex 的本轮可执行内容保存在 SSD 私有目录 `gpu_probe_access_r211/windows_codex_prompt.md`。它先检查现有 WSL 环境，在 Windows 侧校验证书和包，进入 WSL 执行 `wsl_cuda_probe.py --run --output <新目录>`。子进程最多 180 秒，首先真实运行 CUDA 点云算子，然后运行原预训练网络；遇到环境/算子错误保留失败，禁止 CPU 回退或修改原环境。

## 剩余工作

实际 CUDA 算子和一次网络推理已由用户回传成功记录；本地接收原始证据、通信端到端延迟、当前任务输入的实时推理仍待验收。健康声明、显示 GPU 和软件测试不能替代这些验收。完整补视任务仍未通过，高成功率批量实验尚未开始。

闭合后的抬升/保持按用户要求延期；原无抬升任务在缺少实测电子皮肤时返回 `GRASP_HOLD_UNVERIFIED`，不能改写为 SUCCESS。原预测门控对抬升证据的要求仍需与本阶段范围明确对照，未更改或绕过。

依据：[NVIDIA CUDA on WSL](https://docs.nvidia.com/cuda/wsl-user-guide/index.html)、[GraspNet 官方安装说明](https://github.com/graspnet/graspnet-baseline)。不升级 Windows 驱动或 WSL CUDA Toolkit，也不在 WSL 安装 Linux 显卡驱动。NVIDIA 技能目录已检查，没有为此次已有 GraspNet/WSL 接入安装额外技能。

## 用户回传及独立通信接线更新

2026-11-06（洛杉矶日期）用户报告：Ubuntu-20.04 WSL2，Python 3.8.20，Torch 2.4.1+cu118，CUDA Toolkit 11.8.89，RTX 4070 Laptop。原版 PointNet2 扩展 SHA256 `e0ee59c7a86f2be15c1174a47615c6828c50a056ef7637d6b3a9d4185eb680e5`，24 个原生源码匹配；KNN 没有单独做算子执行验收。一次推理正常退出，模型加载 5.724 秒，前处理 70.15 ms，推理/解码 817.38 ms，后处理 253.71 ms；候选 936 → 353 → 51 → 1 → 返回 1。输入原始时间戳未改。上述是用户报告的实测值，尚不能声称 Ubuntu 已逐文件复核。

新增接线位于本目录 `gpu_channel.py`、`gpu_broker.py`、`gpu_wsl_worker.py`、`gpu_windows_bridge.py`。只替换原客户端 `_request_bytes` 传输，保持原编码、协议、候选和任务检查。任务进程禁网；WSL 推理进程禁网；Windows 独立进程进行固定来源、认证和 TLS 约束下的数据转发。原 8766 四个 GET 与查看器不变，不使用生产 8000/8001。

具体运行、版本和阻塞状态见 [GPU_LINK_20261106.md](GPU_LINK_20261106.md)。有 CUDA 候选、显示刷新或通道注册均不代表补视抓取通过。
