# 手动清理 no-op 候选的独立实际差异审查

结论：实际候选符合本轮限定范围。唯一改变的方法是 `_physical_reference_transaction_hold()`；只在 `manual_cleanup=True` 且原静止、位置和 SDK 同词条件已满足时省略重复 publish。未发现放宽门限或跳过最终提交的变化。该结论是离线代码和既有测试证据审查，不是部署或实机验证。

## 已复算的身份

共同候选目录：`/home/zhuyupei/alicia_wa_full/.runtime/automatic_grasp_20261124t121330209019z_1a67e8/offline_cleanup_candidate`。

| 文件 | SHA256 |
|---|---|
| 正式基线 `motion_gateway_node.py` | `ab8515aa7a7a4c5174f5408e70ab0b6a4143abe9b95bf1a5b18d45c1d273c323` |
| 独立候选 `motion_gateway_node.py` | `d83d6b017e87ba630726944411c7d10e6da758c6d085891b303d55efd17770c5` |
| `motion_gateway_manual_cleanup_noop.patch` | `5c10a566578bf28ab77cf1c326a59ccc24a690253b20f3536a4acf5a84f3e5d1` |
| `test_cleanup_candidate.py` | `66a9be0431ecaf4dc46a0431f994d905f9757a4177c298ee50b5828cb63d0718` |
| `fixture.stderr` | `131ada48eff8e974e8206b5df845a87dd97876cb22dd5e90b4ffdd43d5d4f150` |
| `verification.json` | `b440d67c5490659a8359c7734621a2fe47f8d401db443c8ff4f1ef26994f0b2f` |

正式基线绝对路径：`/home/zhuyupei/alicia_wa_full/.worktrees/protocol-v3-upgrade/src/alicia_flexible_grasp_supervisor/scripts/motion_gateway_node.py`。本审查未写入该文件。

## 逐项核对

| 要求 | 实际候选与依据 |
|---|---|
| 非 manual 路径保持 | `already_synchronized` 初始为 False，仅在 `if manual_cleanup` 中可能变 True；因此非 manual 仍执行原 publish，循环中的两个 `require_stationary=False` 与原缺省/显式 False 等价。既有 fixture 对正常完成和原 lease 截止两种情况逐项比较原版与候选调用轨迹、返回值和发布内容。 |
| 原 `1e-12 rad` | 进入 no-op 前的 `matches_same_word_target()` 拒绝最大误差大于 `1e-12`；原循环最终 `<=1e-12` 条件保留。 |
| SDK 同词 | 新 helper 按 `ARM_NAMES` 规范顺序重编码 desired，与本次 `sdk_words` 做元组精确比较；每轮 live 仍要求两端 SDK 词等于相同目标。实际 manual 调用方仍由这些词构造 canonical 目标，未改变。 |
| desired 速度、加速度精确零 | 首次 no-op 探针调用原 `_stationary_controller_reference(names)`，其缺省 `require_stationary=True` 逐项检查 `value != 0`。no-op 等待中继续使用 require_stationary=True，原最终精确零检查也保留。没有将微小非零值截断、归零或改成容差。 |
| 原输出 gate、pending、反馈、所有权和 epoch | 原 `live(require_stationary=True)` 保留；no-op 每轮额外要求 stationary，仍调用原 typed 查询和新鲜 accepted 反馈；两端 output_gated/pending/同词检查未删除。 |
| 原期限与 0.30 s 等待 | 原 timeout、duration 配置读取和合法性检查、deadline 起算和非 manual lease min 均未修改。`sent` 仍在 publish 分支前取得，无提前 return，必须等到新 desired 的时间戳严格大于 `sent+duration`；当前原 duration 为 0.30 s。no-op 初次读参考消耗已存在预算，没有增加期限。 |
| 等待中数据变化 | no-op 每轮检查静止与同词目标；偏离即抛错，没有在 no-op 等待中改走新的自动 publish 或刷新任务起点。 |
| 原双端 commit | `_cleanup_manual_physical_reference_lease()` 及 `PhysicalReferenceLease.manual_cleanup_commit()` 均未改动，依然在 hold 返回后执行同一上下文验证和双端 RELEASE_COMMIT，并核对原 binding、同词、pending、stationary 及 ungated 回执。 |
| 其他源码与判据 | 只读 AST 对比确认唯一变化方法为 `_physical_reference_transaction_hold`；该方法之前、之后的文件字节未变。C++ `stable()`、SDK 编码、ARM、超时和动作门控未改。 |

首次 no-op 探针失败时，候选捕获的仅为原 `ObservationPathError`，随后继续原同步 publish 路径；它没有把失败探针当作成功。非静止、过期、名字错误等仍不能选中 no-op；原路径与其拒绝行为仍在。`ARM_NAMES` 在正式模块已有顶层导入。

## 已有测试结果的审查

没有重复执行测试。已读取最终 `fixture.stderr` 与 `fixture.exitcode`：13 个命名用例通过，原始退出码 0，日志记录运行 1.007 s；`patch_check.exitcode` 为 0。最终 `verification.json` 另登记临时副本应用补丁后与候选直接比较一致，退出码 0。清单保留了先前夹具的退出码 1 及原因：合成时间戳对象按身份比较，后仅修正夹具值相等方法；没有把该早期错误记成通过。

用例覆盖：原重复 publish 可触发建模的 phase 5 故障；同目标浮点偏差时不发布但等待新状态；关节名重排；超出目标误差时原发布路径；非零导数不选 no-op；首次探针瞬时非零后的原行为；SDK 不同词；初始与等待中所有权、epoch、反馈、gate、pending、typed 回执、位置和导数变化；控制器时间未跨原 duration 时按原 timeout 退出；非 manual 正常和 lease 截止路径等价；变化范围仅一个方法。

夹具使用 AST 提取实际原方法与候选方法，以及原 `_stationary_controller_reference`、`_sdk_arm_words` 和 hold 构造方法，不导入 ROS；时钟、传输、typed 状态和 native watchdog 响应为合成替身。因此这 13 项没有实际执行 C++ 监督器、完整 RELEASE_COMMIT 调用链或真实控制器。双端 commit 的保留依据是实际源码差异核对，不能把该测试结果写成双端实机释放通过。

## 保留边界

- 未部署、未执行恢复、未调用 ROS 或设备；审查只新增本文件，没有修改候选目录、正式树或 SSD 原件。
- 本候选针对已证实的 manual cleanup 重复 hold 引起的严格静止资格失效；不修复、不解释 Gen8 的原 `REFERENCE_ARM_INVALID`。
- 如获准部署，必须重新核对上述实际文件哈希和作用中的运行实例；离线通过不自动授权动作或宣称抓取成功。
