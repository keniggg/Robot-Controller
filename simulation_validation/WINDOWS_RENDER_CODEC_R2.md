# Windows Codex：审阅无损编码候选 R2

这次只更换独立 RGB-D 渲染器的数据编码，不改 MuJoCo 3.2.3 环境、OpenGL 探针、实际场景、物理参数、帧率或时戳。现有 8766 查看器和 8769 CUDA 监听器继续运行。没有新的物理抓取或抬升授权。

旧四文件源码和 R586 会话已封口。R2 是单独的候选版本，不是对用户原四个 SHA256 清单的替换解释。包中只有 `render_wire.py` 与 R1-fixed 不同；它来自 Ubuntu 独立候选文件 `simulation_validation/render_wire_v2.py`。另外三文件逐字节不变。`render-wire-r2.patch` 给出完整差异，只涉及 encode_pixels / decode_pixels。Windows worker 的来源检查、TLS 固定证书、零步进、失败不重试行为保持原样。

## 本地操作

1. 从 `https://192.168.26.129:8770/render-kit.json` 与 `/render-kit.zip` 下载。使用现有 `E:\Mujoco\GpuInferenceService\access.json` 的证书、证书 SHA256 和令牌；先核验证书再发送令牌，不输出凭据。此次是有限的只读交付，`/session` 返回 503 是正常等待，不表示渲染故障；它不会创建失败会话。
2. 将 ZIP SHA256 与 Ubuntu 当前交付消息中的值交叉核对，再核对 ZIP 内 `reviewed_files.json` 四个哈希。不同则停止，不自行接受新值。保留旧 `r1-fixed` 和所有历史回执。
3. 解压到新的独立目录 `E:\Mujoco\GpuRgbdRenderer\r2-codec`，审阅四份源码和补丁。沿用 `E:\Mujoco\AutoExperimentBridge\.venv\Scripts\python.exe`；不安装依赖，不改 Python / MuJoCo / 驱动 / WSL。此处仍是原生 Windows 渲染。
4. 核验现有渲染 worker 的实际命令行、源码路径及 PID。在旧渲染会话已结束、仅等待时，只停止这个独立 RGB-D worker 及其会重启旧 worker 的专属启动器，防止两个版本竞争注册。不要按旧 PID 盲杀；不要停止查看器、CUDA 监听器或其他进程。使用独立的 `runtime-r2` 与 `STOP-R2`，旧目录保留。
5. 先运行计划检查，再启动新渲染 worker 常驻等待：

```powershell
$renderPython = 'E:\Mujoco\AutoExperimentBridge\.venv\Scripts\python.exe'
$renderAccess = 'E:\Mujoco\GpuInferenceService\access.json'
$renderRoot = 'E:\Mujoco\GpuRgbdRenderer'
& $renderPython -B -s "$renderRoot\r2-codec\windows_render_worker.py" --access $renderAccess --output "$renderRoot\runtime-r2"
& $renderPython -B -s "$renderRoot\r2-codec\windows_render_worker.py" --run --watch --access $renderAccess --output "$renderRoot\runtime-r2" --stop-file "$renderRoot\STOP-R2"
```

如实际已验收的 Python / access 路径不同，先核实并使用实际路径，不新建环境。请按本机既有的后台启动方式保持进程；不要让交互命令窗口关闭造成 worker 退出。

6. 回报实际四文件 SHA256、Python 路径、新 worker PID 和命令行、旧渲染 worker 已退出且查看器/CUDA 仍运行。此时仅报告本地审阅和等待，不声称历史帧时延或完整任务已通过。

Ubuntu 收到本地审阅完成回执后才创建全新会话，先跑固定 120 个历史状态。禁止复用 R576 的失败会话或 R586 的已完成会话。新的真实 GPU、光学、源状态字节、整数时戳及 p95 ≤ 66.666667 ms 均须重新实测。此次候选在 Ubuntu 离线输入上通过不等于 Windows 已达标，更不等于补视闭合成功。

## 离线依据与保留限制

R590：120 帧、三种固定编码、每帧三次，1,080 次全部 RGB / float32 位恢复一致。基线平均编码 72.515 ms，选中可逆差分+字节平面方案 33.365 ms；响应约 1.488 MB → 0.426 MB。

R591：同一选中编码只优化连续数组拷贝，120 帧、两实现、各三次，共 720 次全部通过，压缩字节流也完全相同。候选平均编码 25.643 ms，解码 20.029 ms。这是 Ubuntu 单核测量，不是 Windows 时延预测。

R592/R593：函数采样发现 zlib 是剩余编码开销的主要部分；固定 DEFAULT / RLE / HUFFMAN_ONLY 三策略对照保留全部结果。RLE 打包快约 6.3 ms，但响应增加约 30%；Huffman 更慢且更大。本包保留 DEFAULT，不宣称这是实际链路最优值。

Ubuntu 同时增加实际链路分段计时，用下一次真实会话区分接收、JSON、校验、落盘和消费端的耗时。未降低原门限，未采用有损深度、降采样、补造时间戳或跳过物理检查。已知离线编解码预算仍较大；下一次真实 120 帧试验可能继续不达标，应保留失败并按实际分段数据定位，不自动重试。
