# 真实调用点与实现差异

以下行号来自 sources/callpoints 的冻结候选副本，不代表当前正在运行的生产进程。精确原路径、旧 SHA、新副本与新 SHA 见 sources/path_mapping.json、final_path_mapping.json、callpoint_mapping.json；来源摘要 retained，不改旧字节。

| 原调用点 | 新独立接口 | 保留的语义 |
|---|---|---|
| realsense_manager.py:462 `def read(` | OwnerBinding.read / MeasurementBridge.begin_read,end_read | 唯一原 read；每次纳入/终态；保留返回及异常 |
| realsense_manager.py:322 `def _read_stage(` | OwnerBinding.install.stage / PhaseJournal.stage | 原各 stage enter/complete/error 和错误发生时历史状态 |
| realsense_manager.py:359 `def _raw_frame_diagnostics(` | OwnerBinding.install.raw / MeasurementBridge.raw_frames | SDK帧号/时间域/原生两平面，不再SDK read |
| realsense_manager.py:593 `def _filter_stationary_depth(` | OwnerBinding.install.gate / encoder_evidence | 消费原 provider 单次结果，门限不变 |
| realsense_manager.py:676 `def _filter_regional_stationary_depth(` | OwnerBinding.bind_regional | 原 regional._passive_process 阶段与 reset，不新增filter |
| realsense_manager.py:170 `def _reset_stationary_history(` | OwnerBinding.install.reset / history_reset | 原 epoch/reset 事件；记录器不主动重置 |
| upstream_capture.py:83 `def descriptor(` | owner_descriptor.descriptor / MeasurementBridge._complete_pair | 原同读payload+原返回；六平面与身份/hash核对 |
| camera_node.py:759 `def _passive_notice(` | ResearchHost.call_publisher,publish_returned / bridge.publication | 独立caller的实际publish组件与所有终态；不导入生产CameraNode |
| camera_node.py:770 `def _observe_stationary(` | ResearchHost.observe_context | 原连续命令与accepted完整消息；不调用控制或资格provider |
| camera_node.py:776 `def _setup_passive_context(` | ResearchHost.observe_context / context_from_tape.derive | 未来已有回调传TF/TF_static原bytes/definition；本host不创建订阅 |

原始配置 canonical JSON/SHA、实际内存 runtime_profile、5个方法磁盘和加载 SHA 分开；高级 JSON 采用 owner 线程上的边界 serialize_json 原字符串及 SHA；原 preset baseline 在内存存在时按原字符串保存。边界读回不冒充逐帧新查询，设备 serial 缺证 unknown。owner/epoch/历史token/资格/reset贯穿 read 与 pair。

相对于旧准备版，本轮增加实际 bind_live/host 与 owner 方法包装、异步进程传输/写入、三个独立截止以及采后从同一磁盘 tape 推导 context 的能力。保留旧 pure validators 和 PhaseJournal。没有修改正式 camera_node、参数/门限/运行锁；没有执行 sources/callpoints 中任何设备/服务入口。

所有 read 阶段自动由原 _read_stage 桥记录；regional 的内部 _passive_process 仍须真实独立 owner 提供（否则明确桥故障，不用模拟绕过）。发布终态包含 publish_complete/failed、not_due、replaced_pending、expired/future/invalid_clock/failure/close/discarded 及 rejected busy/generation 等；每个成功pair必须具组件终态。本完整性首段的drop也记失败，不把选择性发布伪装全源。

TF/上下文规则继续复用旧内容、覆盖、时钟、缺失检查。研究预算null不作为绑定前禁止条件；采后unknown仍不会写完整窗口成功seal。源端SDK帧号、发布API、观察序号与writer_seq各自独立；source_stamp_ns在本host明确为host wall read完成，非ROS/曝光校准时刻。
