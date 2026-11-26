# R1671 独立接收端发布计时冻结方案

## 输入和判定口径

以 `render-aae7b418fe414da79d16f3cdb5df9e50` 的记录为基线。120 个状态沿用 R1657 的 `render_states_r874/historical_inputs.json`，SHA256 为 `f2067b610129e4e64d507ec12d64f88aa5cdc72e97568dbbb3b5671af46c2bfe`。留存源码清单 `source_manifest_r1646.json` 的 SHA256 为 `fbac8efa3720e72bac416aabe4a2299cb35c0f3118694b043d819d676b8198a8`。

完整链路沿用 `created_monotonic_ns` 至 `received_monotonic_ns`。起点在 Ubuntu 状态字节准备完成、发布请求之前。终点在 Ubuntu 读回响应并完成 RGB-D 校验后、消费回执发布之前。帧 0 单列，温态帧 1–119 直接计算逐帧总耗时的 p95，门限为未取整的 `1000/15 ms`。HTTP ACK 仅用于交接诊断。R5 编码和原请求时限保持原值。

## 冻结来源与改动范围

工作树 HEAD 为 `6c6c9146b78648c36d3ca6935cbb214023e85b56`，实际来源以字节哈希为准。

| 基线文件 | SHA256 |
|---|---|
| `independent_history/receiver.py` | `3cf5661be2cafd540145cd14b0497cc83434d1e1dd8f6d6ebf3dc357f276d04a` |
| `simulation_validation/render_broker.py` | `8b20fc18a93641208e5f04fbd6893d9ce32acaf458d1223378ce8ac147fcdd3e` |
| `simulation_validation/render_spool.py` | `ba5dcba726d5c2aa589c25c503e1a2113d9b4922c1ec17d7fa16ac5e0682f449` |
| `simulation_validation/render_channel.py` | `b5b2388de088fd3e775fc702f49cbb615d92074121959b65069ce63a6834ed22` |
| `simulation_validation/render_handoff.py` | `4379f7356e15e6b694be2a86a7e53632fa8d8d7df49d376f1b0a8961561ca35b` |
| `simulation_validation/render_history.py` | `4c55551ff536a7871954762654e04c066b2eb1bb15989222126ea7278c88ac29` |
| `independent_history/windows_one_shot.py` | `7a08cea6b61eb4c8f03e7946aada97309a7fa0793c6bafe90828081d2a723181` |

拟新增 `receiver_publish_timing.py` 作为独立接收端候选。仅在该候选的 broker 子进程对 `response.json` 发布计时。仍按排他创建临时文件、序列化并附 LF、一次写入、上下文退出关闭、原子替换、临时文件清理的顺序调用。其他消息沿用原发布函数。消费者子进程从固定 SHA 的 `RemoteRenderer.capture` 加入读取调用采点，使用原来的读取、校验、回执和超时逻辑。原路径消息、HTTP 响应与正式服务保持原样。派生接收端源码由独立会话引用及派生隔离清单绑定。

## 已冻结采点

所有带 `_ns` 的采点是 Ubuntu 主机 `CLOCK_MONOTONIC` 的原始整数纳秒。`stamp_ns` 是原始源时间戳，用于关联。broker 和消费者只在同一启动和时钟命名空间内生成跨进程间隔。每条测量关联 `session_id`、`frame_index`、`sequence`、`stamp_ns`，并附 `run_id`、`cycle`、`model_sha256`、`state_sha256`、`pixels_sha256`。

| 字段 | 直接采点 |
|---|---|
| `json_serialize_begin_ns`、`json_serialize_end_ns` | 在临时文件打开后，紧贴 `dumps(reply)` 调用前及返回后 |
| `temp_write_begin_ns`、`temp_write_return_ns` | 在原单次 `f.write(payload)` 调用前及返回后 |
| `temp_close_complete_ns` | 写入所在 `with` 上下文正常退出后，包含上下文的隐式缓冲关闭工作 |
| `replace_begin_ns`、`replace_return_ns` | 紧贴原 `Path.replace()` 调用前及返回后 |
| `consumer_read_begin_ns`、`consumer_read_return_ns` | 紧贴原 `Path.read_bytes()` 调用前及返回后 |
| `capture_begin_ns`、`consumer_validate_complete_ns` | 原有完整链路的起点、终点 |
| `temp_flush_begin_ns`、`temp_flush_return_ns`、`temp_fsync_begin_ns`、`temp_fsync_return_ns` | 原逐帧路径无对应的显式调用，记录为 `null` |

每帧的时间点留在两侧本进程内存。消费者在历史入口结束后保存，broker 在最后一条结果响应及其原跟踪处理结束后保存，正常关闭时可保存尚未输出的部分样本。输出损坏或中途被强制终止应作为采样缺失。原发布或读取失败继续走原处理路径。诊断写入与合并均位于逐帧测量区间外。

离线关联后用 `consumer_read_begin_ns - replace_return_ns` 计算 `replace_return_to_consumer_read_ns`。它是有符号持续时间。若为负数，`consumer_read_started_before_replace_return` 为 `true` 并保留两原始时间点，读取持续时间仍独立计算。替换实际可见时刻、缓冲关闭内部的隐式刷新边界、存储设备持久化时刻和调度贡献均无独立采点。缺失边界留 `null`。

## 当前验证范围

语法检查和本机临时目录中的离线结构、字节等价、异常传播及读取重叠检查。保留基线及已完成会话。本阶段不分配或发布新会话、端点或物理任务。实际复测以两端独立计时准备齐为前提。
