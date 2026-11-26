# SIM-VT-INDEP-01 视触觉共观测与交付时序报告

**NOT_MEASURED。** 本轮没有在线物理源。当前 carton 共观测、推理耗时、交付延迟和决策取用时间均无测量值。

| 记录项 | 已有证据与 ID | 本轮仍缺 |
|---|---|---|
| 物理与图像 | 冻结 worker 记录 `run_id/real_mj_step_calls/simulation_time_sec/producer_monotonic_ns`；RGB-D 路径记录 `frame_index/cycle/sequence`，原 `pipelined_rgbd.py:15–111` 有 capture 和 owner receive 的单调时间字段。 | carton 同试次精确的曝光物理步、模型摘要及每帧实际输入接收。owner 收到渲染包与估计器收到预测各自记账。 |
| 视觉处理与取用 | TRACK/QUALITY 可核验 `source_step/delivery_step`；该 schedule 标为归档名义回放。冻结检测、跟踪和 Q1 都已有参考代码。 | 同一帧 ID 的 YOLO / V1 / V2 开始完成、Q1 完成、发布、估计器实际收到与引用决策。同步计算若阻塞，保存原实测跨度。 |
| 抽象触觉 | GRIP-01/G0 的 `abstract_delivery.jsonl` 和 `online_decisions.jsonl` 中已有 `source_tick`、采样/交付物理步、单调时间和决策执行证据。该示例 `observation_valid=false`，属于原 r27 组件。 | 同一 carton 试次中由既有生成器交付的有效抽象触觉，与预测消费回执通过决策 ID 对齐。原始接触力仅供生成器；物理标签独立封存。 |
| 时钟 | 本地可记录 monotonic ns、仿真步和 run ID；原流程可选择跨进程渲染。 | 新研究消费者的消息 ID、宿主/进程单调时钟归属及端点记录。没有共享时钟或校准证据的跨主机结果不计算端到端延迟。 |

后续同一决策下，视觉和触觉均应可核验 `采样 ≤ 交付 ≤ 引用`。仿真帧龄用实际积分步差计算，处理与交付延迟用可比较的单调时钟计算。分别标记 detector-derived、tracker-derived、stale-prior、no-valid-visual-observation。 [原始证据定位](../source/input_hashes.csv)
