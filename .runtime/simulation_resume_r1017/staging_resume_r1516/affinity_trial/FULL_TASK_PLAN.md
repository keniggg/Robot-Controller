# 下一次完整任务 CPU 对照：精简接线方案

本文件只记录静态准备。本文未执行测试、物理或服务，也未修改已封口的 ARM1516–1518 补证、原1511审核器及运行源码。父代理已报告：1520应用、active1521冻结、1522检查启动；实际完成状态以父代理回执为准。

## 唯一运行因素与基线

- 基线为1510原任务及修正审核1518，source1506。1518结果SHA256为 `6f87a41dc2b847463537fda8a8a5547e69b79a769f78c431c0a93adcb27de32a`。
- 候选source1521 SHA256为 `cbe6e048db8ddf56cdc96dd16dc8d524eba4878e81d071aeae9fb7cd49f55348`；仅既有 `process_affinity.py` 改为4f41候选，另有新测试/runner/选择record。
- 明确策略是 `physics2_graph4_prediction2_v1` **及全部现有线程绑定**，不能解释成单独增加graph核数。实验总预算仍是CPU4…11。physics4/5，graph6…9，prediction10/11；六向rank0…5主线程仍使用6…11。
- 保持1510的场景、initial姿态、world、原始算法及已选候选、scene fault、模型、速度参数、物理/source时钟、所有门限、观察器容量、RGB-D/CUDA版本和无抬升边界。只有一次完整任务，无自动重试/换场景。
- `production_candidate_record`、`perception_candidate_record`、`arrival_input_capture_record`、`sensor_stream_codec_record`必须与1506原引用完全一致。1520/1522/1523和下一轮plan/launch均显式绑定唯一新`process_affinity_record`。

## 八helper接线及编号

沿现有八类helper结构保留执行入口，不新增通用框架。预算/预检1524、plan1525、launch1527、link1528、render1529、physics1530、review1531、load1532。保持已有pause模板、fresh会话、存储守卫和owned-unit清理约定；复用已审阅的数据/隔离接口。

1. **预算1524**：仍为12GiB任务增长、20GiB SSD下限、32GiB启动准入，启动时重新绑定实际挂载身份、可用量和负载。不能沿用1510当时可用空间。
2. **共享support**：保留现有历史来源链。新增明确1506→1521精确delta；旧1471→1506 caller链改作历史证据，不再断言1471是当前对照源。资格读取1523，要求fresh7、47绑定完全等于1521期望、真实import审计和seal；保留1404的246、1445的200、1503的61各自执行manifest和实际依赖字节证明，不把它们重标成1521新执行。特别1503默认off manifest检查必须针对历史1506构造，不能套用当前1521。
3. **plan1525**：paired baseline绑定1518而非1494；绑定1520/22/23和新role record，固定single A case。30项物理、arrival dataset、caller binding三类结果继续分别列出，增加独立CPU策略实际接线结果。
4. **launch1527**：以1510实际argv为母本，只改输出/新source/新qualification和新会话引用。不要从1391 argv盲改，因为它旧phase qualification断言不适用1523。原动力学、clocks、fault、gate、CPU总预算不变。R5渲染/CUDA各新鲜会话，既有worker字节不变，不安装或重启Windows环境。
5. **review1531**：保留1511除必要来源/路径接线及ARM修正之外的逻辑；替换ARM有缺陷的component telemetry读取块为下述严格graph证据helper。增加CPU实际绑定审计，不能声明“原30审核AST完全未变”，应声明物理阈值/通过语义保留、ARM取证实现已修正、其余29物理检查体一致。
6. **load1532**：保留2秒/1000样本、原owned-cgroup/停止契约及事件增量上限，只加下述线程affinity取证。helper源码及新增测量字段随plan冻结；新测量开销与baseline区别如实报告。

## ARM新trial修正：独立提取，保留1516–1518原件

当前`arm_graph_evidence.validate()`前段专用于纠正1511：固定旧review SHA、manifest1506、旧TypeError及32项旧失败组合。该入口不能直接给1530调用，也不能删掉旧补证约束来兼容新任务。

按根代理确认的最小实现，1511前段source/action/lifecycle审核完整保留，只替换3313–3323的物理交叉核验。trial_wiring独立准备小helper；新review传入**本次manifest/config/已核lifecycle与suppressed集合/实际trajectory和SDK路径**。expected manifest/root来自冻结plan，不由被审证据自行声明。其输入没有`original_review`或“旧TypeError必须出现”的前置要求；run_id、goal_id、step、epoch全部从本次已绑定记录推导，不写1510常量。zero-suppressed显式保留原行为：已通过前段lifecycle覆盖且数量一致时，无物理抑制对需要交叉核验，不强制造出抑制事件。helper及提取层通过plan helper refs冻结，不改source1521运行集合。

以下原严格条件保留：

- 所需worker/graph/execution/ARM/feedback/C++/SDK/original ARM源码逐个绑定本次manifest；actual configuration、私有graph模式、无硬件、source时钟和原ARM callable严格核对。component三个字段必须存在且为null，此适配不扩展到component模式。
- 原100ms drain、固定action start/deadline、原四份输入字节、原native predicates和不重试条件保持；生命周期与本次已验证action一一覆盖、step/source_ns有限严格整数且不重复。原workflow的bootstrap/action覆盖契约保持，不能放松为任意“存在一个报告”。
- 完整trajectory哈希校验，按实际suppressed集合一次扫描提取每个step与前一step；同一run/model/cycle、相邻真实mj_step、epoch映射、有限8维ctrl完全相同。不要约束无关的后续step。
- `commanded_velocity_rad_s`键必须存在。非null时必须为有限、非bool、8维且全部为0；null只表示当前graph模式不适用，不能转换为0或空表。
- 每个suppressed step均须有唯一的保留SDK实际写入回执，实际位置/7个整数SDKword与ctrl/lifecycle相同、`motion_intent=false`、source age不超过500ms、顺序严格，且该保留写入与suppressed step之间没有新的实际提交。零速度依据是原source-bound `suppress_commit/_stationary`执行条件及对应证据，绝不是null字段。
- 缺字段、错源、缺回执、乱序/重复、非零/NaN/布尔速度、控制值变化、component冒用、错run/model/epoch、跨本次输出路径必须拒绝。新提取层必须校验原文件及行哈希，不能只验证内存字典互相一致。

原25例及1516实际回执保留不变。验证新helper时复用原25种输入/负对照（不把预期拒绝改成允许），经显式adapter将旧fixture的已验证运行摘要传给通用核心；按实际收集登记为新helper的重新验证，不能借旧25通过冒充新helper已测。只补必要的冻结manifest上下文不匹配/证据路径越界测试。以后1530自身的实际证据作为新run验证，不伪造跨run成功fixture、不预填step或goal。确切用例清单须实现后冻结。

## CPU实际线程证据与最小sampler patch

启动回执与运行采样分别验证，不能混为一个“进程mask”。

- physics、graph、prediction及六向worker的`cpu_affinity.json`：本次policy record/source/预算/实际PID一致；所有startup现存线程有actual核集合、`all_existing_threads_verified=true`，各role实际分配正确，有限最多256线程/3轮。
- perception由graph继承6…9；sensor由physics继承4/5且原`inherited[-2:]`不变。核对各runtime PID/net namespace及sensor cpus，再由采样验证运行中线程。线程创建继承不等于每时刻实测，报告startup与sample覆盖区间。
- 六向worker依次先执行prediction全线程绑定10/11，创建writer/加载backend，再把主线程绑到rank核6…11。`direction_contract.json`只证明最终主线程。已存在writer/native线程可能仍为10/11，后续从主线程创建者继承rank核；不能要求这些进程全部线程都是rank核。逐线程sample保存真实mask，并与允许的创建阶段/来源约束对应；非主线程允许10/11或本rank单核，不能仅用“属于总预算”代替核验。
- 明示共享：rank0…3主线程6…9与graph共享；rank4…5主线程10/11与prediction共享，其余方向线程还可能共享prediction。不得声称三类计算完全独占。
- 在现有sampler的`ROLES`增加`simulation_validation.observation_search_process`；仅遍历实际owned unit cgroup中的PID。每个thread现有stat/schedstat字段旁增加`sorted(os.sched_getaffinity(tid))`，记录process/thread starttime以防PID/TID复用，并保留执行中的线程清单变化/退出取证状态。限制每进程<=256线程、每样本有限owned PID数；超界记不完整而不偷偷截断成通过。不额外修改任何affinity。
- 对进程退出的ENOENT/ESRCH记录瞬态状态，不当作实际mask；其他读取错误必须报告。startup回执及direction_contract作为策略接线证据，2秒sample作为描述性测量，未采到的worker/阶段和线程变化明确列出；不把未采到改成通过，也不新增连续完备采样门槛阻塞物理任务。
- sampler每次采样加本地wall/CPU开销字段，说明1512没有affinity读数且未列方向worker。相同2秒周期和有限取证不会成为物理参数变化，但新测量字段是一项观测差异，不能把总wall差直接宣称完全相同观测条件下的纯CPU因果加速。

## 必要验证范围与报告

1522实际50（固定8核单worker零skip）+1523实际7已由根代理报告通过，246/200/61按实际依赖字节保留。新增ARM helper由trial_wiring准备必要定向验证；CPU startup reviewer仅补record/mask越界或缺失的必要负例，低影响只读sampler不建单独测试框架。最终精确测试名单随实现冻结，不自动扩成旧全套回归。

开跑前冻结八helper与最小patch，核对launch argv归一化diff、所有选择record、47资格绑定、来源变化列表。stage耗时、每步controller/graph、CPU runnable/wait、render等待、seal耗时分别报告；初始scene相同但live输入与规划路径未必逐帧相同。只有轨迹/动作阶段及输入可比时做对应耗时比较；不同路径的总wall仅是本次实际表现。完整补视闭合、dataset覆盖、CPU接线和实时性能继续分别结论，仍无硬件/抬升结论。
