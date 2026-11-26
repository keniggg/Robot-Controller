# 交给 Windows Codex 的对齐清单

请先准备独立 Windows R5 入口的计时和本地审核。使用已审核的本机 Python、MuJoCo 及 R5 编码，计时点留在 Windows 诊断日志，HTTP 请求和响应字段保持原样。原历史输入为 R1657 的 120 个状态，已与 R1671 逐帧核对。输入清单 SHA256 为 `f2067b610129e4e64d507ec12d64f88aa5cdc72e97568dbbb3b5671af46c2bfe`。准备完成后回传独立入口源码 SHA256、字段表、样例及核对的输入 SHA256。新会话 ID 和端点由 Ubuntu 在两端都准备好后另行提供。

## 每帧身份

主键为 `session_id`、`frame_index`、`sequence`、原始整数 `stamp_ns`。另存 `run_id`、`cycle`、`model_sha256`、`state_sha256`、`pixels_sha256` 交叉核验。`stamp_ns` 在 JSON 保持为精确的十进制整数，表示原始源时间。Windows 在接到有效 `/next` 任务后补齐此前的 HTTP 采点和帧身份。空轮询没有帧身份。Ubuntu 与 Windows 以主键关联，跨主机比较各自的本地持续时间。验收终点为 Ubuntu RGB-D 校验完成，Windows 的 ACK 采点另作交接诊断。

## Windows 入口需记录的边界

下表字段为 Windows 本机单调时钟整数纳秒时间点，`connection_reused` 为布尔值。各时间段分别从本机采点计算。失败或缺少独立观测的采点用 `null`。

| 字段 | 采点 |
|---|---|
| `next_headers_received_ns`、`next_body_read_complete_ns` | 有效 `/next` 的 `getresponse()` 返回后、完整响应体读取返回后 |
| `next_request_validated_ns`、`render_begin_ns` | 任务检查通过后、现有渲染计时起点。重复执行的原有输入检查继续保留 |
| `encode_complete_ns` | 原有编码完成边界，在 `/result` 发送前 |
| `result_json_begin_ns`、`result_json_end_ns` | `/result` 请求体 JSON 序列化调用前后 |
| `result_send_begin_ns`、`result_send_return_ns` | `/result` 发送调用前后。本机调用返回表示本机提交边界 |
| `connection_reused`、`connect_begin_ns`、`connect_end_ns` | 逐请求记录是否复用。新连接采现有 `connect()` 调用前后，覆盖现有 TCP/TLS 建连。只有实际可独立采到时才记录各自的 TCP 与 TLS 边界 |
| `ack_headers_received_ns`、`ack_body_read_complete_ns`、`ack_accepted_ns` | `/result` 的响应头返回、完整回执体返回、原逻辑确认接受 |

使用 `perf_counter_ns()` 或等价的本机单调时钟标记上述边界，样本先留在内存，在测量区间之外保存。相关路由的连接复用、发送、读回与错误处理顺序沿用原入口。

## Ubuntu 新增字段

发布和读取日志分别保存在独立接收端的 `broker/response_publish_timing.json` 和历史消费者目录的 `response_read_timing.json`。`response_timing.json` 保存关联后的每帧记录。时间点和持续时间的单位均为 ns。

| 字段 | 类型与边界 |
|---|---|
| `json_serialize_begin_ns`、`json_serialize_end_ns` | 时间点。响应 `dumps(reply)` 调用前、返回后 |
| `temp_write_begin_ns`、`temp_write_return_ns` | 时间点。临时文件的单次 `write()` 调用前、返回后 |
| `temp_close_complete_ns` | 时间点。临时文件 `with` 上下文正常退出后 |
| `replace_begin_ns`、`replace_return_ns` | 时间点。`Path.replace()` 调用前、返回后 |
| `consumer_read_begin_ns`、`consumer_read_return_ns` | 时间点。消费者调用响应文件 `read_bytes()` 前、返回后 |
| `capture_begin_ns`、`consumer_validate_complete_ns` | 时间点。原完整链路起点和校验终点，帧 0 单列，性能门限仍为 `1000/15 ms` |
| `temp_flush_begin_ns`、`temp_flush_return_ns`、`temp_fsync_begin_ns`、`temp_fsync_return_ns` | 时间点。逐帧发布无显式调用，值为 `null` |
| `consumer_read_duration_ns` | 本机持续时间。消费者读取返回减读取开始 |
| `replace_return_to_consumer_read_ns` | 跨 Ubuntu 进程的有符号持续时间。读取开始减替换返回，要求同一 Ubuntu 启动与时钟命名空间 |
| `consumer_read_started_before_replace_return` | 布尔值。上一间隔为负时为 `true`。时钟或任一采点缺失时为 `null` |

以下为联合记录的**示意值**，用于核对重叠时的符号及整数格式。

```json
{
  "session_id": "<new_session_id>",
  "frame_index": 11,
  "sequence": 19,
  "stamp_ns": 1794419578280898726,
  "run_id": "<run_id>",
  "cycle": 0,
  "model_sha256": "<model_sha256>",
  "state_sha256": "<state_sha256>",
  "pixels_sha256": "<pixels_sha256>",
  "capture_begin_ns": 1000000000,
  "json_serialize_begin_ns": 1030000000,
  "json_serialize_end_ns": 1032000000,
  "temp_write_begin_ns": 1032100000,
  "temp_write_return_ns": 1032400000,
  "temp_close_complete_ns": 1032600000,
  "temp_flush_begin_ns": null,
  "temp_flush_return_ns": null,
  "temp_fsync_begin_ns": null,
  "temp_fsync_return_ns": null,
  "replace_begin_ns": 1032700000,
  "replace_return_ns": 1032800000,
  "consumer_read_begin_ns": 1032790000,
  "consumer_read_return_ns": 1033100000,
  "consumer_validate_complete_ns": 1043000000,
  "consumer_read_duration_ns": 310000,
  "replace_return_to_consumer_read_ns": -10000,
  "consumer_read_started_before_replace_return": true
}
```

关闭上下文内部的缓冲刷新、文件在替换调用内部的实际可见时刻、设备持久化时刻和各线程调度贡献无独立采点。消费者计时记录来自正常消费回执路径，未形成消费回执的帧可能缺少采样。进程在诊断缓冲写出前被强制终止也可能留下缺失记录。
