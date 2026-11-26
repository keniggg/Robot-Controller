# Windows R4 本地审阅与切换

这是独立 MuJoCo 仿真的候选升级。仅 `render_wire.py` 与 `windows_render_worker.py` 改变；`render_state.py`、`gpu_wire.py` 必须与 R3 逐字节一致。四文件准确 SHA256 在 `reviewed_files.json` 和下载描述符中。

## 审阅范围

- 默认仍为首帧 120 秒、后续帧 2 秒；只有会话显式声明 `complete_closure_task`、`physics` 时钟及 `source_time_functional_4s_v1` 才接受后续帧 4 秒。
- 4 秒是这次有限功能对照的资源上限，不是测得的渲染性能标准。5 秒网络限制、1800 秒会话上限、序号和原始捕获期限保持；禁止重新计时或重试失败请求。
- 失败时记录处理阶段及已完成的渲染／编码耗时，排除像素内容、令牌和请求头。结果提交前超时也须保留已完成计算的耗时。
- 实际成像、深度单采样、编码、模型、相机参数、快照还原和零物理步进规则保持。查看补丁核对这些边界。

## 本地操作

1. 使用已有 access 的证书固定验证和令牌下载 `https://192.168.26.129:8770/render-kit.json`、`/render-kit.zip`。先核对 Ubuntu 提供的 ZIP SHA256；哈希不符停止，不替换校验值。
2. 审阅两份补丁，安装至独立 `E:\Mujoco\GpuRgbdRenderer\r4-functional`。沿用现有原生 Python/MuJoCo 3.2.3；不安装依赖，不修改源码。原 R3 目录与历史会话保留。
3. 完成本地无副作用语法/导入及计划检查，再仅优雅退出 R3 独立 RGB-D worker。8766 查看器与 8769 CUDA 监听器保持运行。
4. 沿用现有查看器虚拟环境启动：

```powershell
& 'E:\Mujoco\AutoExperimentBridge\.venv\Scripts\python.exe' -B -s 'E:\Mujoco\GpuRgbdRenderer\r4-functional\windows_render_worker.py' --run --watch --access 'E:\Mujoco\GpuInferenceService\access.json' --output 'E:\Mujoco\GpuRgbdRenderer\runtime-r4' --stop-file 'E:\Mujoco\GpuRgbdRenderer\STOP-R4'
```

5. 回报 ZIP 和四文件 SHA256、真实 worker PID/命令行、旧 R3 worker 已退出及查看器/CUDA 是否维持原 PID。不要回传 access 的令牌。

下载服务是只读交付，限时 30 分钟；`/session=503` 是正常等待，不能据此创建、重试或宣布会话通过。过期只报告，由 Ubuntu 创建新的有限交付。

先等待 Ubuntu 新建的 120 个历史状态会话（仍为默认 120/2 秒）。新源码需要真实 Windows GPU 成像验收及来源绑定；R3 历史资格不能冒充 R4 资格。之后才可进入另行冻结的完整补视至双侧受力闭合任务。此次不运行真机、不抬升，不宣称实时性能通过。
