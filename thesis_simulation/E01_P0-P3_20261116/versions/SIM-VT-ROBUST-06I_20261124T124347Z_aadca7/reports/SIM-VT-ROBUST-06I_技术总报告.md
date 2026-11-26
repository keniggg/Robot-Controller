# SIM-VT-ROBUST-06I 技术验收

**首次 2 ms 准入为 BLOCKED，有效积分预算为 0。** 指定哈希的历史 MJB 未在已查范围内找到。两个最终候选均停在模型加载之前，当前没有可签发的首步申请。

## 冻结模型的来源与检索结论

所需文件为 `inputs/frozen_stop_bench.mjb`，SHA-256 为 `d552981ff54d2c32d0db776b0d26658778e6f424652b55d996681e5da097f645`。06A 的 `SimulationSink` 将模型序列化到内存中的 uint8 数组，随后计算摘要。四份历史结果记录了相同摘要。现有记录可以确定所需字节的身份，无法证明当时曾将文件落盘或后来删除。

论文 SSD 检查了 195,550 个普通文件、8,090 个按内容去重的 ZIP/NPZ 容器、207,423 条 ZIP 目录记录。检索覆盖 06-PREP 至 06H 父目录、交接包、嵌套成员和来源索引。与文件名无关的模型头筛查和重点范围的整文件 SHA-256 均有明细。初次续扫的 69,201 个异常成员经相同容器哈希的可读原件逐一补读，遗留 0 项。另有 19 个外部路径按指定名称和备份线索定点检查。搜索范围不涵盖未挂载的 Windows 存储或任意私有备份。最小补件是上述哈希的历史文件及其原件/归档成员来源。[最终检索回执](../mjb_recovery/final_receipt.json) · [来源链](../mjb_provenance/evidence.json)

## 最终候选与状态

06H 原完整包（3,448 个条目）、原小包（222 个条目）、Windows 复核包（273 个条目）分别按各自清单校验。06H 发布清单摘要为 `564b5b76f98c0f69cb62e6c6862a69ecc10c5e13869f3592d4d5aea2c2f2ff7a`。签名覆盖 76 个候选成员及 19 个外部依赖摘要。[身份回执](../audit/input_identity.json)

| 最终候选 | SHA-256 | 静态直接 mj_step 调用点 | 本轮模型加载 / 原生预检 |
|---|---|---:|---|
| native_zero.so | `b57f897231db08679ae3a5c7a4dd58ae159b6660defdce6deccd417ce5f53a62` | 0 | 0 / 未运行 |
| native_one.so | `ffb5fbafa44aaa2e7140a22721111b72fbea19a29076bb1ef3e7a3100be838fc` | 1 | 0 / 未运行 |

两份 ELF 都导入 `mj_loadModel`。签名实现按固定目录读取且在加载前校验 MJB 摘要。正常派发入口 `driver_native.approved()` 还会无条件拒绝，原拒绝码是 `NATIVE_ADMISSION_BLOCKED_XML_COMPILER_NO_QUALIFIED_MJB`。该字符串属于冻结的 Python 准入层。最终 C++ 候选实际包含 MJB 导入；运行目录、签名、只读父版本和正式授权均须分别满足。技术核查未改变该拒绝。[正预算候选独立核查](../admission/positive_candidate_review.json)

108 个冻结 binary64 输入合计 864 字节，时间槽为 0。第 0 行双指**控制参考**为 −24.990 / +24.990 mm；同一输入中的双指 **qpos** 为 -24.989523904 / +24.990466630 mm。全表保留各槽二进制位型。两候选各自的主状态读回、FCL 前后哈希、运行时队列、实际所有者和浮点环境都没有实测值。冻结的 85 对参考距离中，最小项为 Link1 对 fixed_base_mount_geom，104.900001 mm。当前候选碰撞数及实测净距未知。图 4、图 5 将来源值和缺测值分别标记。[逐槽输入](../final_elf_preflight/frozen_slots.csv) · [逐对参考与实测栏](../same_state_fcl/pair_reference.csv)

**历史计数更正继续有效。** 06H 两次成功 XML 编译各自对临时 MjData 做过验证积分；全进程至少两次，精确总数未知，正式主状态与试次均为零。06I 实际 mj_step 调用、积分、模型加载、XML 编译、执行器派发、方法 B 运动、正式试次、硬件连接、RGB-D 曝光、YOLO 前向、正式授权签发及消费均为零。P2 未获得任何 MJB 加载前后拦截计数样本。[历史原回执](../inputs/06H/atomic_preflight/qualification_receipt.json) · [当前零加载回执](../mjb_zero_step_load/receipt.json)

## 依赖、截止与信任链

19 项外部依赖原件在 Ubuntu 均与签名清单一致，包括 Windows 先前只能看摘要的 12 项，完整交接包保留 19 份依赖原字节。每个候选使用独立装载器进程，在受保护预初始化阶段从 `/proc/self/maps`、`dl_iterate_phdr` 及源文件检查 14 个共享库。5 个 Python 来源核对文件身份。正式 worker 启动数为 0，实际 worker 的库映射和 Python 模块来源仍待核实。装载器夹具存在一次早期对照失效，修订后的对照及原失败记录一并归档。[逐项依赖](../runtime_dependencies/dependency_matrix.csv) · [装载器回执](../runtime_dependencies/summary.json)

终端条件上界 0.03113479698499538 小于 1/32；32 个叶节点全部覆盖。归档 247 个前缀、493 个时序和 986 个在途条件已按来源复核。宿主标量浮点探针通过，最终 worker 对相同状态和浮点契约的实测仍然缺失。[数值证据](../audit/certificate_binding.json)

父子握手复用 06H 的 52 类软件用例记录。本轮仅复核软件来源与时序。持久预约、文件和目录 fsync、最终时钟检查、原生入口的证据范围见逐事件表。06H 正常软件替身从 PREPARED 至 ACK 为 4.697014 ms，替身入口距 350 ms 截止还有 337.106 ms。最后一次读钟与原生调用之间存在操作系统调度窗口，普通 Linux/VM 下缺少最坏界。对真实候选的原生握手、排队开销和截止符合性均无实测。[逐事件记录](../parent_child_handshake/events.csv) · [截止回执](../final_deadline/timing.json)

发布签名可核验。部署约定的 7 个登记、见证和台账位置均未出现。39/39 项本地软件用例取得预期结果，覆盖过期、重复预约、竞争、见证失联、台账重开和未知结果闭锁。生产授权公钥仍为 UNBOUND；机外见证未部署验收。给过 GRANT 后回滚整台虚拟机的防护仍需来自来宾系统之外的独立证据。正式票据签发、消费均为零。[信任与部署报告](../trust_anchor/生产信任根与机外见证资格.md)

## 首次积分准入矩阵

| 项目 | 结论 | 可复核的范围 |
|---|---|---|
| 01 MJB exact bytes | BLOCKED | 覆盖范围内没有要求的原始 MJB。四份 06A 记录保存摘要。 |
| 02 MJB zero-step load | NOT_RUN | P1 缺件。未运行反序列化测试，全进程入口计数器前后均无读数。 |
| 03 Final ELF identities | PASS | 两份签名内 ELF 逐字节匹配，直接 mj_step 调用点分别为 0 和 1。 |
| 04 Final state: 108 slots | NOT_RUN | 864 字节冻结输入可核对，候选 MjData 未创建。 |
| 05 Same-state FCL: 85 pairs | NOT_RUN | 签名距离表有 85 项，两个最终候选均无本次实测。 |
| 06 Worker dependencies | PARTIAL | 19/19 源字节，两个受限制装载器各观察到 14/14 原生依赖。5 项 Python 仅核文件。 |
| 07 A_R/32 floating-point | PARTIAL | 归档终端证明与本机标量浮点探针吻合，32 叶、0 未决。 |
| 08 247 / 493 / 986 | PASS | 归档 CSV 文件、行数及标识复核。通过范围为冻结组合与证明来源。 |
| 09 Production issuer | BLOCKED | 独立授权公钥、指纹和审批人未登记。 |
| 10 Off-guest witness | BLOCKED | 机外见证未部署验收；本地并发、持久化和回滚故障已测。 |
| 11 Parent-child handshake | PARTIAL | 封存 06H 软件替身及当前源码次序可核对。 |
| 12 Final deadline | PARTIAL | 350 ms 同机单调时钟协议与有界退出策略有记录。 |
| 13 Single-use budget | PARTIAL | 编译预算、候选签名、正式审批与持久预约分离；正式有效预算为零。 |
| 14 Crash and no retry | PARTIAL | 已核查替身故障回执和本地持久台账失联、竞争、过期及未知结果闭锁。 |
| 15 Post-step audit | PARTIAL | 冻结核验器覆盖前后状态、FCL、一步返回及停止锁存；无原生后继样本。 |

各行的缺项、依据文件和哈希见[准入矩阵](../admission/matrix.csv)。[八图清单](../figures/manifest.json)逐图绑定数值源、绘图脚本、PNG 与 PDF。

本轮技术资料已归档。首次积分授权保留为零，正式 M0–M6 保持 HOLD。
