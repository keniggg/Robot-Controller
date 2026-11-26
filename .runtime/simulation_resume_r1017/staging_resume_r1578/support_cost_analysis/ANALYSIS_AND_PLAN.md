# 首次规划诊断开销：定位与隔离候选

当前只实现 staging 候选和有限组件入口，未应用、未执行，当前 1583/source1562 保持原样。候选仅改变 `PlanningDiagnostics.capture_observation_support` 的录制编码；原支持面/可见性/路径检查、输入对象、返回对象和异常保持原样。observer 8→32、线程策略、通信合并等其他候选不进入本对照。

## 已有证据能说明什么

来源逐项 SHA 在 `EVIDENCE.json`，两份原报告保持不动。

| 真实计时 | 1567 记录 | 能证明的范围 |
| --- | ---: | --- |
| 首次等待 preview | 189.109813830 s wall | 包含感知、规划、诊断、消息交接等的外层等待 |
| 显式 replan_execution 服务 | 0.591377667 s wall | 不是首次完整 preview 计算 |
| 正式 selected-goal native plan | 0.005772410 s wall | 发生在显式 replan_execution 返回后，不能用它解释前面的 189 s |
| 六方向 worker 父端总时长 | 0.964776523 s wall | 并行请求的总区间，不是六 worker 时长相加 |
| observation-search 输入录制 | 0.287924945 s wall | 独立计时，不是 support 录制 |
| PlanningDiagnostics.instrumentation 总计 | 154.528025698 s wall | 所有诊断包装的累计开销；含锁等待，跨调用区间可能重叠 |

原 support 函数没有单独 wall/CPU 计时；当前记录也没有分开 array→list、JSON 编码、write、读回、SHA。因此不能从 189 s 扣掉 154.5 s 得到“算法净时长”，不能把 154.5 s 全归为 SSD I/O，更不能根据 83.8 MB 文件体积或 mtime 推算耗时。

源码指出一个具体、可泛化的热点：`capture_observation_support` 先执行原 `fn`，成功返回之后，在 recorder 的 RLock 内同步编码 ticket/result。旧 `encode` 在每层先调用递归 `plain(value)`，随后再逐个子节点调用 `encode`；`write_new` 又对整份编码树递归 plain、pretty JSON、写文件、逐字节读回、再读文件计算 SHA。大 ticket 因而被多次遍历。

两份原报告分别 83,769,557 / 83,761,827 bytes，实际大块是 `ticket.payload[0]` 内的七个 489×653 图像矩阵：color、depth、mask、original_sample 的同三项和 target_depth。两份 ticket 的 JSON 语义完全相等；同一 ticket 内 color 和 depth 与 original_sample 逐值相等，但 **两个 mask 不相等**，不能按字段用途或对象类别合并它们。第一份 support `ok=true`，第二份 `ok=false`，原结果均须保留。

这不证明 support 计算本身没有成本。原调用还包含视野验证、原 `qualify_contract_path`、跟踪合同/关节余量证明；这些方法不在本候选中删除、缓存或调参。第二份失败也不作为“无用记录”删除。

## 候选的实际范围

- `planning_diagnostics_candidate.py` 是当前原文件的隔离副本；AST 对比只有 `capture_observation_support` 改变。`capture_gate` 包括其已有嵌套 plain 行为均保持原样。
- 新 `support_diagnostic_codec.py` 单遍处理 ndarray、NumPy scalar、ROS message、dataclass、Mapping、tuple/list 和标量。ticket ndarray 用 NPY 保留 dtype、shape、原 strides、writeable 和元素字节，按文件内容 SHA 去重；每次引用/复用实际核 SHA，不依据 ticket/object id 假定底层数组不可变。
- result 子树仍用旧 JSON 语义，包括支持面判据、reason 文本、NaN/Inf 的旧显式表示以及 ROS type/MD5/wire hex/SHA。只有 ticket 数组变为引用；根 schema 明确为 2，并标注 codec 名。旧 schema1 原文件不改写。
- 文件仍同步保存，保留 256 次录制上限和原诊断异常语义；不增加后台队列、改变原判定、吞掉原函数异常或伪造记录完整性。记录失败只产生原有类型的 diagnostic error，原 fn 的同一个返回对象仍交回算法。
- JSON 保留原 `write_new` 的逐字节读回与独立文件 SHA 检查，没有只算内存 SHA 后声称落盘。NPY 每次写/复用也实际读回核 SHA。没有 fsync，因此 write 计时是主机文件 API/缓存行为，不是存储器物理落盘时延。
- writer 只允许当前已隔离实例的已绑定输出根。blob 文件必须是该报告目录的直接子文件、名称匹配内容 SHA；禁止 symlink、越根、dtype/shape不符和不受支持的 object/structured 数组，有限制的大跨度布局直接拒绝诊断而不影响原 verdict。
- 数组 decode 恢复元素字节、dtype、shape、记录的 strides 和 writeable；**不恢复跨数组对象身份、共享 buffer/alias 图或内存空洞原字节**。这只是诊断读回，不能作为原算法内存对象完整重放。

source_stamp 仍在原 fn 返回后、录制锁内、编码前读取真实 bus 值；没有改写任何源时间。新增小型 `_metrics.json` 记录原 fn 的 wall/本线程 CPU、锁等待、ticket/result 编码、NPY、JSON、写入、读回和 SHA 分段。编码总量包含 NPY 子阶段，不能和其子阶段相加；完整 recorder 指标也包含小回执写入，回执自身明确记录它排除的区间。

## 消费者与后续接入边界

对 simulation_validation、生产 src 和当前/历史完整任务 review helpers 的检索，没有发现完整任务 reviewer 直接消费 `observation_support_*.json` 的 ticket 图像。直接旧语义断言位于 `test_planning_diagnostics.py`。本候选保留 result 字段，但 schema2 和额外 `_metrics.json` 仍是显式记录格式变化，不能把旧单文件 glob 断言称为无影响。

未来消费者必须按完整正则 `observation_support_[0-9]{4}.json` 选报告，不能把 `_metrics.json`/`_error.json` 当作算法报告。读取顶层报告应先对可信 record ref 调用 `checked_path`；`read_record(path)` 是解码器，**它本身不证明顶层 JSON 的来源 SHA**。blob 的 SHA/根限制则由 decoder 实际执行。

当前 decoder 与 writer 都限定隔离输出根，足够本组件。未来 host reviewer 若需要解码，须拆分只读 decoder 的显式 expected-root/ref 契约；不得伪造 INTEGRATED_SANDBOX 环境绕过。若 host 只核指标和 refs，则无需读取图像。该后续接口不在当前 1583 或本组件候选的运行范围内。

## 冻结输入与有限组件

`PREPARATION.json` 固定两份原 JSON、原 source1562、三个候选/测试源及 child runner；精确 inventory 为 26 项。`run_support_diagnostic_component.py` 复用现有隔离 pytest 收集/运行入口，不创建物理图、渲染、网络或设备。root 在完整任务结束后单独执行，不与 1583 抢资源。

两份历史 JSON 已丢失原 ndarray dtype、strides、可写性和别名，**不能冒称恢复原 typed ticket**。组件仅将七个图像矩阵以 `np.asarray` 构造显式 derived fixture，逐值核对旧数值；ROS 消息则可凭原 type/MD5/serialized_hex/SHA 精确重建并重新序列化。support 返回值是已存判据，由只检查输入对象身份的 spy 原样返回，**不重新运行 support 算法**。

每份输入各执行一次旧 recorder 与候选：第一份 A→B，第二份 B→A。旧 recorder 的实际产出必须逐字节等于原 JSON；候选经 root/SHA 校验与 legacy view 展开后，也必须重建同一旧 JSON 字节。两个不同 mask 必须指向不同 blob。输入数组字节、dtype/shape/strides/writeable 以及原对象/返回身份均不得被修改。

独立边界例覆盖 C/F 布局、负 stride、NaN payload/带字节序值、空数组、零维、重叠只读 stride、修改可写对象后不误用旧 blob；负例覆盖 SHA、dtype、shape、跨度、越根、symlink、混合 marker、object dtype；原异常身份、录制失败后原 verdict、256 上限和调用后源 stamp 独立检查。

资源计划：1 个独立文件、1 个 worker，BLAS=1，沿用已评估 8-CPU 隔离预算而非改变 current role policy；执行前实测 CPU 配额、内存/负载、SSD 挂载与至少 20 GiB 余量。预计输出包含两份约 160 MiB 的旧格式对照及有界 NPY，不复制历史原件作为输入。收集单独 ≤30 s；实际单次组件 ≤240 s，不自动重试。资源不足先留证，不并发当前物理任务。

## 计时与接受口径

旧 recorder 的 write_new 仅在组件中换成逐表达式相同的分段计时版本：plain、JSON/UTF-8、实际 write、原 byte readback、实际 file SHA。旧 JSON 字节相等验证它没有换编码或删验证。spy 返回点到 write_new 入口另记直接 wall/CPU 时间括号，包含诊断遍历和 wrapper/锁开销，**不是纯 ndarray.tolist 或支持面计算耗时**。不对嵌套计时相加或相减来制造“净 CPU”。

主要 A/B 指标为每份相同 derived 输入的完整 recorder wall/线程 CPU、实际输出字节，以及各阶段独立计时。候选指标包括它新增小 metrics 回执的完整临界路径成本。输入读取/派生 fixture 构建不放入 recorder 计时，也不把它隐藏成在线已经零开销。

语义/负控全部通过才可讨论速度。有限性能筛选要求两份输入候选 recorder wall 和线程 CPU 均低于旧版、总输出字节均减少至少 50%；即使达到，也只证明该冻结诊断组件有收益，无统计泛化保证，不证明全任务 189 s 可节省多少。没有单独 support 原算法实测，不补造其耗时。后续一轮真实完整任务还须核原完整链路和新增诊断计时，不自动部署真机。

依赖范围：拟改变一个现有源 `simulation_validation/planning_diagnostics.py` 并新增一个仅诊断 helper；生产算法、evidence.py、capture_gate、observer 和所有门限不变。源码 manifest/application 与新的实际 import 审计由未来独立应用步骤生成，本目录不占用 active source 编号。是否复验旧资格/接线按其实际 import 与最终改变源的交集决定，不默认重跑 246/200/7 或全部 61；未实跑的检查继续明确未实跑。
