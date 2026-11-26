# Manual cleanup 的独立只读审查

本次仅分析既有 JSON 与源码；未运行 ROS、设备、恢复服务或测试，未修改正式源码。以下事件编号采用 JSON `events` 数组的 **0 起始索引**。

## 原始证据与身份

- 输入：`/home/zhuyupei/ssd_data/实验记录/Robot-Controller/maintenance/automatic_grasp_20261124t121330209019z_1a67e8/instrumented_cleanup.json`
- 输入 SHA256：`d5f0cd3bf306d5f3999b2ed4670e9201d1d14af5cbec97a5d10161985053f739`
- 共 413 个事件，`dropped=0`；`grasp_submitted=false`。
- `motion_gateway_node.py` SHA256：`ab8515aa7a7a4c5174f5408e70ab0b6a4143abe9b95bf1a5b18d45c1d273c323`。
- `physical_reference_contract.hpp` SHA256：`5ff7a68a574e0f7c3ef95552d440819b38efe1122e6314b0add4f445efba76f4`。
- 两份源码均位于 `/home/zhuyupei/alicia_wa_full/.worktrees/protocol-v3-upgrade/`；本次只读。

## 可以精确关联的失败边

1. 事件 204、205：硬件端与驱动端已处于 `phase=5`、`REFERENCE_MANUAL_RELEASE_OUTPUT_GATED`，且 `stationary=true`。
2. 事件 207：JTC desired 的六轴速度、加速度均精确为零。
3. 事件 209：gateway 发布一条 `time_ns=300000000` 的控制器 hold。目标与原有 desired 的最大绝对差为 `2.220446049250313e-15 rad`，原 SDK 词未变化。
4. 事件 210：JTC 状态时间戳为整数 `1795522976828101382`。desired 位置仍保持原值，但 desired 速度最大绝对值为 `1.143279912980447e-21 rad/s`，加速度最大绝对值为 `1.123993155340821e-16 rad/s²`，均非精确零。
5. 硬件端事件 215、216 与驱动端事件 219、220 的 `controller_stamp_ns` **均精确等于** `1795522976828101382`。对应顺序为 `stationary=false`，再由 phase 5 进入 phase 6，报 `REFERENCE_MANUAL_CLEANUP_SOURCE_CHANGED`。同时 `evidence_valid=true`、`pending_complete=true`、`manual_reference=true`，SDK 词仍为 `[795,2201,1912,2027,1787,2077]`。

源码 `physical_reference_contract.hpp:121–130` 的 `stable()` 对 desired 速度与加速度逐轴要求 `==0`；上述非零值足以令该谓词失败。`manual_clearable()`（348–351 行）调用同一 `stable()`；phase 5 的 `check()`（149–151 行）在该资格失效时进入上述故障。故本轮恢复失败的这一条数值与状态关联已经得到直接证据。

接收回调可能批量延迟送达；这里以原始 JTC 时间戳和状态引用字段逐字关联，没有用回调收到时间代替原状态顺序，也没有把未实测的插值内部运算单独写成已证明原因。

## 结论范围

能够确认的是**本轮 manual cleanup 的重复 hold 导致的控制器参考过渡与严格静止资格失效**。这不是实物位移精度测量，也不能扩展为 Gen8 原 `REFERENCE_ARM_INVALID` 的根因。Gen8 当时的精确 ARM 失败状态反而记录 `stationary=true`；其新 GoalID 输入时间戳没有留存。

## 最小候选是否可行

可在独立候选评估一个仅限 `manual_cleanup=True` 的“已满足目标则不重复发布”分支；不修改 C++ `stable()`，不调宽任何数值门限。

候选进入条件应同时满足：

- 先执行现有 `live(require_stationary=True)`，保留真实手动所有权、原 epoch、双方 gated/pending 和 SDK 词验证。
- 用现有新鲜控制器参考读取路径取得同名六轴 desired，位置距本次 canonical 目标逐轴不超过原 `1e-12 rad`。
- 重新编码 desired 与 canonical 目标均得到本次 `sdk_words`，仅位置接近不能替代同词检查。
- desired 速度与加速度逐轴精确为零；非有限值、长度或名字不符仍按原检查拒绝。

全部成立时，唯一可省略的是 `trajectory_command_pub.publish(hold)`。不提前返回，不跳过既有等待循环，不修改 `sent` 起点或 `sent+duration` 条件；仍等待后续新鲜控制器状态跨过原时长、再次核对 `1e-12` 与精确零导数，重复原 `live()` 和末尾 `live(require_stationary=True)`，最后仍由原 `manual_cleanup_commit()` 执行双端 RELEASE_COMMIT。非手动清理和不满足进入条件的路径保持原发布行为。

这样可避免对已达到同词目标的参考重复插值，同时保留原等待、保护和提交条件；仍需独立候选离线验证，不能凭本说明部署。

建议的离线覆盖：已同词且目标误差在门限内时不发布但继续等待与提交；超过 `1e-12`、跨 SDK 词、非零或非有限导数、名字/顺序错误时不能走该分支；等待中所有权、epoch、SDK 词或位置变化仍拒绝；没有 `sent+duration` 后的新鲜状态仍超时；普通 prepare/release 路径不受影响；保留初始失败回执，不生成抓取成功结论。

本审查未实现候选，也未执行上述测试。
