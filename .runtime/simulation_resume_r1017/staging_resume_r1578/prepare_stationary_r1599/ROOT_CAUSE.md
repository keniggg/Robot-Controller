# 1599第一次拒绝：PREPARE与空闲保活写入的交接窗口

结论：此次直接拒绝由原C++静止契约的pending_complete=false触发；已保存状态不支持“机械臂仍在运动”或“计算预算超时”解释。事件与源码共同指向一次内容完全相同的空闲SDK保活提交先更新了成功写入时间，而端点订阅缓存尚未收到这次提交。这个交接窗口使严格的“观察到的SDK时间必须等于最新真实写入时间”条件不满足。完整字段、日志行和SHA见[EVIDENCE.json](./EVIDENCE.json)。这不是已执行的修复或确定性复现。

## 精确链条

1. C++端点events行9739/9740，在source_ns=1794712971073696205（相对物理epoch97.400秒）发布driver/hardware均stationary=true、pending_complete=true，SDK/encoder/controller分别为1794712970973696205、1794712970975696205、1794712971061696205。
2. virtual_feedback行3106记录同source时间的真实有界执行器写入，next_real_step=48701、motion_intent=false；SDK words与此前3104完全一致，均[1434,1791,2664,1839,1069,2402,1000]。随后实际反馈保持同一编码器位置，物理qvel约1e-14量级。它是相同hold的保活重写，并未提交第四个运动目标。
3. 端点行9741在同source时间处理唯一driver PREPARE（operation1）并返回REFERENCE_PREPARE_NOT_STATIONARY；行9742的SDK/encoder/controller时间仍与此前一致，evidence_valid=true，但pending_complete=false、stationary=false。
4. 原task内transaction_receipts仅有这次失败prepare；hardware PREPARE、COMMIT、ARM尚未执行。原Python _state收到success=false立即抛PHYSICAL_TYPED_REJECTED，后续预抓取未下发。source_admission明确通过：SDK/encoder/controller年龄分别100/98/12ms，仍在原500ms上限内；execution_timing剩余compute约53.002秒、execution约1123.542秒。因此不能把后续停止/缺失当作十个新根因。

## 具体谓词与对应来源

- physical_reference_contract.hpp:122要求pending_complete；其prepare():197同时检查stable、baseline SDK words及epoch。实际返回state明确pending_complete=false，这一项本身足以解释拒绝。
- virtual_execution_reference.cpp:35–46从真实已提交written/target/velocity构造pending_complete，含严格e.sdk_stamp==written_stamp。commit_written在成功driver.commit_command后更新write_stamp并调用environment；SDK发布则经原异步订阅交付。此次最新提交时间比端点缓存晚100ms，直接违反该相等条件。
- 该契约并非只存在于仿真：真实alicia_d_driver_node.cpp:1254同样要求e.sdk_stamp==last_sent_sdk_command_time_；2420–2433先保存成功写入帧/时间，再发布sdk_command。真实回调调度也需验证这个窗口，但仅凭本次仿真不能宣布真机已发生同样race。
- 实际controller_stamp在前后未变；先前同源状态已通过原零期望速度/加速度要求。准备失败后的变化字段是pending_complete，不能因为原stable还检查v/a就把问题归咎于浮点qvel或改成宽容阈值。
- 原完整Prepare请求wire和内部ReferenceEvidence全向量没有单独持久化；本结论使用真实事务元数据、前后端点state、成功写入日志及绑定源码。未把推导字段伪装成已捕获原始消息。

## 与上一轮以及既有屏障的关系

1583成功首PREPARE位于source1794709461699357010，距此前相同SDK words成功保活提交1794709461665357010有34ms，端点已经观察到该新SDK时间。1599恰好在写入同一source时刻准备，端点还保留旧SDK时间。这支持时序窗口解释，但不是完全相同算法输入的因果A/B，不能断言更快诊断是唯一触发因素。

已有ARM写入屏障的安装wrapper先调用original_prepare(lease)，成功后才包装lease.arm；因此它尚未生效就遇到本次失败。另一个reference_write_barrier只覆盖已配对PREPARED/RELEASE_PENDING状态，首次LEGACY→PREPARE也在其范围外。

## 最小可复用后续方向（未实现、未执行）

先做固定输入的端点交接组件：保持同一hold、原SDK码/时间戳/owner/epoch、原C++契约，分别冻结“旧消息已达→同word提交→PREPARE→新消息到达”与“同word提交→真实消息到达→PREPARE”的顺序，直接记录e.sdk_stamp/written_stamp及pending分项。预期前者复现拒绝，后者允许准备；这能把运输交接与运动/几何因素分离。

候选应修复事务边界的一致性：在首次PREPARE之前对已经完成且完全同word的可选保活建立短暂有界写入保留，并让真实订阅排空到本次成功写入，再执行原prepare；或让驱动内部已提交快照与其端点观察来源在同一受控所有权下更新。后一项涉及生产接口，需独立设计/验证，不能靠仿真直接递送伪反馈。单独轮询stationary后再prepare仍有新的竞争窗口；无条件重试、延长deadline或把缓存时间改成当前时间不是等价修复。

必要负控保持：真实目标/速度/夹爪变化不能抑制；未写入、SDK码不符、epoch/owner改变、移动参考、缺失/过期消息必须拒绝；原0.3秒稳定窗口、0.5秒时效、严格期望v/a为0以及既定绝对期限不得放宽。候选不能重新抓取当前失败会话，也不能将组件通过记为完整链路或真机成功。

本次仅只读分析并新增staging证据，未修改canonical/生产、未复试、未启动服务或物理。
