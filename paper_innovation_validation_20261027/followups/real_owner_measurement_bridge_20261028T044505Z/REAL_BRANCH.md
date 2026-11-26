# 真实分支及未来同进程接入

此文件说明已实现 API，下面的接入示例本轮未执行，不是采集授权或 confirmed 票据。真实代码链：

`authorize_live → OwnerBinding → ResearchHost/MeasurementBridge → AsyncWriter(origin=live_observer) → writer_process → postflight`

这个链可以接收实际 owner.read() 交付的 SDK 数据和实际消息对象。只有离线测试调用 offline_test_permit，且强制 synthetic_fixture + 外部访问守卫；不能拿 FixtureOwner 改名为 live_observer。

| 阶段 | 实施条件与现有 API | 不应提前要求 |
|---|---|---|
| 授权前文件检查 | host.py --check-only；检查结构、来源、默认关闭、待确认计划 | 尚不存在的未来记录窗口、未知研究延迟阈值 |
| 授权与实际绑定 | authorize_live 消费外部 approved_once、未过期、exact plan SHA、owner/config/source SHA、N/T/在途/排空/资源界和唯一新输出；bind_live 检查实际加载方法及原 gate 快照 | 已完成本次采后验收 |
| 有限量测 | 给定既有 owner；逐次只调用一次 read；源/发布/上下文事件入队；watchdog 独立截止及收尾 | 先证明研究创新或有完整 TF 覆盖 |
| 采后验收 | 完整磁盘窗口、原始字节/定义、source/observer/writer守恒、TF/时钟/命令关联；缺证 unknown | 用配置声明代替实测或把量测完成改称创新通过 |

调用方未来必须提供的真实对象：

1. 已建立的、独立研究进程中的 RealSenseManager owner（pipeline 已存在、simulate=False、capture_upstream_enabled=True）。本桥不启动/重新打开它，不设置预设或开关。其 5 个方法 read/_read_stage/_raw_frame_diagnostics/_reset_stationary_history/_stationary_history_owner 的磁盘文件 SHA 与 marshal(code) SHA 必须绑定外部 plan；源码必须位于研究根，拒绝正式源码 owner。
2. 实际加载配置、geometry_activation_stamp_ns、runtime_profile 中 unknown/high_accuracy。实际 owner ID 是进程实例/pid/对象/pipeline/SDK 对象的哈希；不是硬件 serial，serial 只接受已读回字段，不伪造。
3. 原 provider 已经计算的一次 gate 快照（source=existing_gate_single_evaluation、相同 owner、value=True、年龄不超过沿用的 0.25 秒）。该快照可在审批后绑定时提供；不得再调用 provider 来填证据或把记录器判断接到控制资格上。
4. 实际发布组件 callbacks 和持续原消息 callbacks。每个声明组件必须包围其真实 API begin/complete/error；API 返回不表示 ROS 传输/订阅者/磁盘成功。异步发布可调用 binding.safe('publication', terminal, snapshot=..., read_id=...)，终态集合见源码。

可执行接入 API 的形状（仅供未来另行授权的独立调用方；此处不生成配置、审批票据或设备实例）：

```python
from research_host import bind_live
host = bind_live(
    existing_independent_owner, actual_loaded_configuration,
    externally_approved_plan, externally_supplied_approval,
    process_instance=actual_process_instance,
    initial_gate=already_computed_original_gate_snapshot,
    publishers=actual_component_callbacks,
)
# 已有观察回调内调用，不创建 ROS Subscriber：
host.observe_context('tf', actual_tf_message)
host.observe_context('tf_static', actual_tf_static_message)
host.observe_context('sdk_command', actual_continuous_command_message)
host.observe_context('accepted_feedback', actual_accepted_feedback_message)
# 选一种 owner 调度方式：start_driver() 接管此独立 owner 的唯一读线程；
# 或在已经明确的唯一 owner 线程使用 read_once / publish_returned。
host.start_driver()
terminal = host.wait(caller_bounded_wait_seconds)
# None 是调用方等待超时，绝不能写成功。还须查看 owner/writer 是否仍在途。
if terminal is not None:
    host.save_control_result()  # 仅控制回执，不是成功封口
```

start_driver 不得与其他直接 owner.read 调用并行。外部线程方式须在同一 owner 线程调用 start 边界读回、read_once，并在最后调用 finish_owner_interval；丢弃/失败发布也须逐项通知。记录器不接管 owner 生命周期；不调用 stop/start/reset/set_option、运动或制动。观察桥失败后 original read 仍按原逻辑返回或抛出原对象，记录只记失败。

边界 advanced.serialize_json 仅在未来已授权的 owner 线程调用；保持原字符串字节和 SHA，区分 preset 已加载字符串、配置 JSON 与实际读回。缺接口/失败时记 unknown；阻塞时 watchdog 限时失败并保留 lease，不假装读回完成。它不查询温度或传感器参数列表。

当前真实分支确实实现；仍缺的是用户授权的真实 owner 实例及当前进程中的发布/上下文实际绑定。没有从现用 CameraNode 获取对象的 IPC 接口，也不能跨进程传递 SDK handle。若只有另一个正式节点里的 owner，本代码不会连接/替换它；须未来另行建立受授权的独立 host 接线。这项现场接入未验证，不能用更多模拟用例替代。

唯一可在本轮执行的公开命令（只读检查，无外部访问）：

```bash
python3 -I -B '/home/zhuyupei/alicia_wa_full/paper_innovation_validation_20261027/followups/real_owner_measurement_bridge_20261028T044505Z/host.py' --check-only --config '/home/zhuyupei/alicia_wa_full/paper_innovation_validation_20261027/followups/real_owner_measurement_bridge_20261028T044505Z/config/live.defaults.json'
```

该命令结构有效时 exit=0，同时明确真实仍 disabled、授权和实际绑定必需。--record/--enable-real 不是偷偷启用的 CLI 选项，会拒绝；真实接收 API 如上，不存在永远 false 的假接收器。
