# 正式仿真 RGB-D 15 Hz｜V1.2 执行前只读核对

依据 [冻结的 V1.2](FORMAL_RGBD_15HZ_ACCEPTANCE_V1_2.md)。本清单是**待批准的计划**，不构成启动许可。V1.2 的时间窗口与统计门限仍不变。

## 预算核对表

核对依据：[R1650 启动及预算](</home/zhuyupei/ssd_data/实验记录/Robot-Controller/maintenance/simulation_supplement_completion_20261109T041430Z/link_r1648/experiments/observer32_full_r1650/plan.json>)、[R1649 正式渲染会话](</home/zhuyupei/ssd_data/实验记录/Robot-Controller/maintenance/simulation_supplement_completion_20261109T041430Z/render_task_r1649/session.json>)、[R1660 正式渲染会话](</home/zhuyupei/ssd_data/实验记录/Robot-Controller/maintenance/simulation_supplement_completion_20261109T041430Z/render_task_r1660/session.json>)、[R1650 CUDA 启动回执](</home/zhuyupei/ssd_data/实验记录/Robot-Controller/maintenance/simulation_supplement_completion_20261109T041430Z/link_r1648/startup_receipt.json>)。下列“历史实值”不等于新轮已生效。

| 限制 | 历史实值、起算点和验收影响 |
|---|---|
| 8770 渲染 broker | **1,800 s**，自 Ubuntu broker 的 `Store` 创建时起算，在监听就绪及 Windows 注册之前；注册不续期。外围 systemd 上限 **1,830 s** 自服务启动起算，不能延长 broker 内部截止。[broker](render_broker.py#L24) |
| Windows 原生 R5 worker | 每个激活 **最多 1,800 s**，从 Windows 开始处理该激活、初始化/注册前起算，取会话时长与 1,800 s 的较小值。实际收发同时受 Ubuntu broker 剩余会话时间和请求剩余时间约束。不能把 Windows 与 Ubuntu 的绝对单调时间直接相减；无响应时还有原 HTTP 5 s 连接/读取超时。[R5](windows_render_worker.py#L184) |
| 8769 CUDA | Ubuntu broker **1,800 s** 自服务内部设定单调截止起算；历史外围 **1,830 s**。Windows 激活获取 broker 剩余时长，再受 bridge/WSL 本地期限约束；实际以最早截止为准。每会话 **最多 32 次领取**，原资格往返同样占用额度；预测请求仍用原协议期限。该额度独立于 RGB-D 帧数，并不保证任务在 60 s 内完成。[CUDA broker](gpu_broker.py#L100) · [Windows 会话剩余时长](gpu_windows_watch.py#L99) · [WSL worker](gpu_wsl_worker.py#L97) |
| Ubuntu 整轮与封口 | 每个正式任务 **1,700 s** 自 Ubuntu orchestrator 启动隔离任务前起算，其中 **60 s** 已预留封口，所以显示放行传给物理 owner 的绝对上限为启动后 **1,640 s**；owner 另取自身起算上限和放行截止的较早者。隔离层 **1,740 s**、systemd **1,750 s** 是外围兜底。传感封口还受 **15 s 无完成进展／60 s 绝对时间**限制，自真实步进结束标记起算，不能把封口余量叠成新的运行期限。[整轮预算](a_physics_run.py#L525) · [放行截止](a_physics_worker.py#L679) · [传感封口](sensor_finalization.py#L1) |
| 源时长与启动看门限 | 正式闭合候选为单轮 **360 源秒**，从真实物理重置/开始步进计；步长 **2 ms**、`time_scale=1.0`、用原 `--pace`，源采样 **15 Hz**。另有图初始化 **120 墙秒**、等待显示放行 **30 墙秒**（打包子调用 **15 墙秒**）、运行中的图 IPC **30 墙秒**、物理进展看门限 **32 墙秒**，分别从原初始化/RPC/放行等待/最后实际进展起算。任务终止、断流、源时长用完、时效/安全检查失败，都可能比名义上限早。[预算约束](source_motion_budget.py#L49) · [图 IPC 看门限](graph_process.py#L28) · [物理循环](a_physics_worker.py#L718) |
| RGB-D 帧数 | **5,402 槽**，从 `frame_index=0` 起；Ubuntu、broker、Windows R5 共用同一会话上限。引导帧和建立 `T0` 的实步首帧各占一槽，不计入温态或交付。最低需要 **902 个不同槽位**；若交付与延迟样本集合在边界不同或还有在途请求，按实际占槽继续记账。历史候选在 360 源秒约可跨过 5,400 个正格点，不等于实时有效交付。[帧数边界](render_channel.py#L75) · [broker 计数](render_broker.py#L92) · [R5 计数](windows_render_worker.py#L194) |
| RGB-D 原单帧期限 | **历史 R1649/R1660 明确为引导 120 s、后续 30 s。** 本次要求是现有协议默认的 **引导 120 s、后续 2 s**，含用于建立 `T0` 的实步首帧。只有新会话**不带 `transport_policy` 字段**才使用默认 2 s；显式填 2 的策略对象不合法。2 s 在正式流水线从原状态冻结前的 `capture_monotonic_ns` 开始，涵盖原传感 IPC 期限，不从诊断新起点或提交时刻重算。现有入口允许此默认分支，但历史 30 s 分支还会在 `/next` 派发后关闭该连接、给传感子进程回写显式设期限；回到默认分支时按其原有行为运行，不手工模拟 30 s 分支的连接方式或改代码。[协议](render_wire_v2.py#L43) · [会话准入](a_physics_run.py#L195) · [请求原期限](render_channel.py#L83) · [broker 连接分支](render_broker.py#L216) · [传感父/子进程](sensor_process.py#L147) |

**配置容量与先触发项。** 以 `T_end = T0 + 60 s`；交付和延迟样本各用 V1.2 原半开窗口。在首个正格点之后取得 900 个源采集机会，源时间需达到约 **60.068 s**（15 源 Hz、2 ms 步长的量化格点），在 360 源秒上限内；这不说明墙钟跟得上。启动前保留历史巡检的双 broker 均有 **超过 1,700 s** 余量、注册及心跳时效合格的检查；计时仍用各自原起点。[历史启动巡检](</home/zhuyupei/ssd_data/实验记录/Robot-Controller/maintenance/simulation_supplement_completion_20261109T041430Z/observer32_full_r1647/orchestrator_recovery.py:256>)。当轮另查实际 `T0` 后 60 秒的物理/任务预算；保守核对相关墙钟上限、渲染 broker 和 R5 能覆盖到 `T_end+2 s`，并在原整轮期限内留足封口余量。窗口内的请求只追踪到各自原绝对截止（不晚于 `T_end+2 s`），超时照记；窗口外完成的帧不补入交付。原 broker 仍须在该请求期限内见到有效消费回执才接受确认，[ACK 规则](render_handoff.py#L29) 不改变验收终点。

若任一限制先到、帧槽已满或任务结束，记录实际触发的限制。健康持续的名义场景中，整轮物理截止早于外围隔离/systemd 兜底；跨服务比较取最早 **绝对** 截止，不能把各预算简单按秒数排序。单帧 2 s、单个真实步进超过 2 s 的独立 `STEP_WATCHDOG`、CUDA 槽耗尽或原任务终止都可能更早；新会话与 `T0` 尚未产生，实际首个限制无法预断。

**历史反证及边界。** [R1650 首个实步回执](</home/zhuyupei/ssd_data/实验记录/Robot-Controller/maintenance/simulation_supplement_completion_20261109T041430Z/link_r1648/experiments/observer32_full_r1650/physics/render_channel/events.jsonl:2>) 从原捕获起点耗时 **3.514 s**，实际靠 30 s 选择通过；若原样遇到该耗时，2 s 会先触发，该轮没有 `T0`。不能跳过此帧。即使用历史成功回执作只读比较锚点，R1650 后 60 秒只有 **186** 个有效新帧（39、37、29、34、30、17）；[R1661](</home/zhuyupei/ssd_data/实验记录/Robot-Controller/maintenance/simulation_supplement_completion_20261109T041430Z/link_r1659/experiments/observer32_withheld_B_r1661/physics/render_channel/events.jsonl:2>) 为 **247**（39、41、37、42、45、43）。这些是旧 30 s 会话回算，证明上限名义允许 60 秒但交付远未到 900。R1661 首帧约 0.149 s，不能当作同一 R1650 初态或新 2 s 配置实证。

## 冻结三轮启动清单

完整 argv、每轮独立路径占位、场景与源码/配置 SHA256 见 [三轮启动清单 JSON](FORMAL_RGBD_15HZ_V1_2_LAUNCH_CHECKLIST.json)。仅保存命令模板，不创建会话、不分配运行 ID、不绑定服务。模板来自 [R1650 的原始 host argv](</home/zhuyupei/ssd_data/实验记录/Robot-Controller/maintenance/simulation_supplement_completion_20261109T041430Z/observer32_full_r1647/start.json>)、[派发给隔离 worker 的 argv](</home/zhuyupei/ssd_data/实验记录/Robot-Controller/maintenance/simulation_supplement_completion_20261109T041430Z/link_r1648/experiments/observer32_full_r1650/command.json>) 和 [原渲染 broker 入口](</home/zhuyupei/ssd_data/实验记录/Robot-Controller/maintenance/simulation_supplement_completion_20261109T041430Z/render_task_r1649/startup_receipt.json>)，只区分新的路径/轮次/归属及本次要求的默认 2 s 会话绑定；旧会话绝不填入模板。

| 轮次 | 三轮共同流程及入口 |
|---|---|
| 01 | 冻结同一输入，创建该轮独立 SSD 目录、8770 渲染会话和 8769 CUDA 会话；依历史 argv 模板启动 `gpu_broker`、原 `gpu_registration_dispatch`、`render_broker`。确认当前工作者注册与 CUDA 原资格后，正式任务命令走 `/usr/bin/python3 -B -m simulation_validation.a_physics_run run`，其内部启动 `isolation → a_physics_worker`。 |
| 02 | 第 01 轮原流程全部关闭和证据封口后，使用第 02 轮 argv 与新路径、新渲染/CUDA 会话及 worker ID，固定输入/配置完全相同。 |
| 03 | 第 02 轮封口后按第 03 轮模板，固定输入/配置完全相同。三轮顺序预定，不替换失败轮。任一安全或基础设施阻塞按原规则停止，并保留未执行轮次。 |

共同负载采用 R1650 的 **A / `centered_004` / `mimic_adjacent_implicit`**，同一矩形盒、场景资产、相机与 `initial_qpos/qvel/ctrl`、**50 mm** 开口、**2 ms**、MuJoCo **3.2.3**；Ubuntu 本机只读核对 `/usr/bin/python3` 为 **3.8.10**。记录的场景规范 SHA256 为 `046ee84e4af3ea0eeb60a25d3f1684049a40e15fedce1e50457e36a5a6fbe0b4`，模型为 `2f7b9f6f3d5226adaa7f3b6eb83c9042592a870ecafd141da13bc647f7a808ea`；每轮传输 ZIP 有自己的实跑哈希。固定任务为原隔离未知物 `unknown / observe_return` 补视闭合链路，使用原算法入口及相同启动请求语义、原生规划、控制与准入策略、原始及派生传感录制、冻结深度扰动和真正 CUDA 负载。[历史任务调用](</home/zhuyupei/ssd_data/实验记录/Robot-Controller/maintenance/simulation_supplement_completion_20261109T041430Z/link_r1648/experiments/observer32_full_r1650/physics/production_graph/original_attempt/events.jsonl:3>) 是原语义证据，不重放旧请求时戳或规划 ID。固定所有输入与配置，不固定算法输出轨迹；保留每轮预测量、运动、反馈与轨迹。查看器固定为 8766 同一订阅与窗口负载，不能仅以 PID 相同断定。

**配置覆盖顺序。** 先以 `source_manifest_r1646.json` 及该模板明确的 CLI/文件绑定进入隔离运行（只读核对 7,660 条 canonical 及 21 条 supplemental 源哈希全部匹配），再由 worker 按 CLI 选择场景、模型、资格/任务与录制。采集频率读取 R1192 冻结图 JSON 中的 `/camera/publish_fps=15.0`（缺失才选 `/camera/fps`）；算法图随后以实际引导 RGB-D 包覆盖其成像/手眼字段，不回写采集率。会话文件独立决定渲染和 CUDA 的生命周期、帧/预测数、源绑定、渲染请求期限。历史文件/覆盖顺序见 [worker 参数读取](a_physics_worker.py#L468) 和 [图内相机覆盖](production_sensor_graph.py#L132)；新轮必须留实际生效回执。

## 拟议采点表

同一 Ubuntu 真实单调纳秒时钟为准。以下是待批准的证据设计，不增加等待、同步 I/O、重试或正式门控。

| 环节 | 证据、关联键与时间点 | 现状 |
|---|---|---|
| 启动与算法图 | orchestrator 启动的 `monotonic_ns`、同轮 `run_id`、生效配置与图进程原 `initialize` 回执/哈希；记录图确认时的 Ubuntu 单调纳秒。[原图启动回执](graph_process.py#L164) | 有原启动事件与初始化成功/时长；同轮就绪串联点待记。 |
| 录制 | `sensor_process/configuration.json`、`runtime.json`、同一引导帧的原始传感流索引/文件证据，若冻结扰动则核对派生流。用 `run_id/cycle/frame_index/stamp_ns` 与引导帧验证关联，记录 Ubuntu 观察到录制成功的时刻。[传感录制](live_telemetry.py#L193) | 已有录制原件及索引；启动就绪观察点待记。 |
| CUDA 与 R5 | CUDA 当轮资格、同会话同 worker 的 CUDA 健康/运行时与图内通道绑定；R5 当轮注册、四文件、场景绑定和引导帧校验；原时效检查所用的 Ubuntu 接收纳秒、状态原件 SHA，关联两个不同的会话 ID 和同一 `run_id`。 [CUDA 时效](gpu_channel.py#L49) · [R5 时效](render_channel.py#L62) | 运行机制存在；留存当时的就绪快照，最后一次状态不能反推启动时刻。 |
| 全部就绪、放行、首个应采集格点 | 全项实际同时满足时记一次 `ready_ns`，记录原放行及首个实际 `mj_step`。真实步首次跨过一个源格点时，在任何等待前记 `due_monotonic_ns`、`run_id/cycle/slot_index/real_mj_step_calls`、原始源时间；首个正格点当场登记。 | 放行/真实步有证据，**缺一次性就绪标记与完整应采集台账**；已跨过未发出的机会不可从分母删除。 |
| 格点、发起、回包、校验 | 以机会 ID 关联 `session_id/run_id/cycle/frame_index/sequence/stamp_ns`，交叉核对模型、场景、状态与像素 SHA；请求原子发布、broker 回包/拒绝、`consumed.json` 逐级对账。保存 [状态字节结束](render_channel.py#L83) 后原有 `now` 为独立 `state_bytes_ready_monotonic_ns`，用 [现有校验终点](render_channel.py#L104) `received_monotonic_ns`。原冻结起点只用于 2 s 截止。首个预定实步帧通过时用该校验点建立 `T0`；ACK 单列。 | 有原请求、回包与验收终点；**流水线字节就绪时间未逐帧单列**。已发布/已校验数量不能补算丢失的源格点。 |

保留启动至就绪、就绪至首帧校验和首帧链路耗时。首个预定格点未发布、超时或校验失败则无 `T0`，不顺延；已有 `T0` 的断流或提前结束沿原窗口记失败。诊断拟用单进程、定容内存记录，封口批量保存，保留失败原因、退出码及日志摘要；溢出或缺尾导致不可复算则证据不足。V1.2 窗口与门限不因收尾改变。

【Windows Codex】须在每个正式新会话本地记录实际 R5 进程 PID/命令行、启动入口及四份源码 SHA256、GPU renderer/驱动/MuJoCo/Python、原始逐帧或失败回执、零物理步进/零步进尝试/无运动指令；另留 CUDA WSL/bridge 实际身份、会话、加载的模型与运行时、资格、真实调用计数/故障和无 CPU 回退。Windows 分段仅用 Windows 本机时钟，按身份与 Ubuntu 对齐。R5 缺少的独立阶段继续标未测，不以 R1676 的独立日志代替。本轮只引用历史回执核对配置，未联系 Windows。

## 剩余缺口与是否阻止执行

1. **阻止执行：正式 2 s 会话及三轮实际绑定尚未生成或核验。** 已明确现有默认协议和模板；必须另行授权并在每轮绑定相同的无策略默认分支、实际桌面/查看器与 CPU/I/O 负载、源清单、当前 worker 注册、独立 SSD 输出和可覆盖窗口与在途请求的绝对期限。历史 30 s 会话不能复用。若无法维持这些原参数与负载，继续阻塞。
2. **阻止验收：采点和台账未实施。** 没有起点、就绪到预定首格点的关联或完整分母，不能执行可判定的正式验收。本轮没有授权实施。
3. **实际性能风险，不能提前判过。** 名义容量足够不等于有效交付 ≥15 Hz。R1650 历史首个实步帧超过 2 s，旧两轮墙钟表现明显不足；这不授权改阈值、调参或改选后续帧。

本轮仅生成清单和方案，未执行其中任何命令、未实施采点、未改服务与参数、未启动会话或物理，也未连接真机。
