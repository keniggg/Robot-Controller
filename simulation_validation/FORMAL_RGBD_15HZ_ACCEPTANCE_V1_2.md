# 正式仿真 RGB-D 链路 15 Hz 验收｜冻结版 V1.2

本版只冻结方案。保留 [V1.1](FORMAL_RGBD_15HZ_ACCEPTANCE_V1_1.md) 原文；其 Windows R5 回执、四份源码哈希、原始证据和待批准的最小采点设计仍适用，以下明确更新负载与起算规则。[R1676](</home/zhuyupei/ssd_data/实验记录/Robot-Controller/maintenance/simulation_supplement_completion_20261109T041430Z/r1676_history_render_archive_summary.md>) 的 120 帧和温态 p95 62.87 ms 仍仅为独立历史渲染基线。

## 正式入口与三轮固定负载

按 [正式入口和约束](a_physics_run.py#L195) 启动三个独立运行及新会话，串行、同一启动模板。保留正式算法图、原生规划器、安全与反馈验证、传感进程和传感流录制、CUDA 通道及真实预测调用。Ubuntu 唯一负责 MuJoCo 步进、源时钟、状态发布和 RGB-D 校验；Windows 正式 R5 仅按状态生成 RGB-D，零物理步进、零步进尝试、零运动指令。8766 查看器保持同一可复核的窗口、订阅和后台负载；8769 CUDA 作为必需负载，不限制为空闲，不人为添加推理、替换后端或删掉高负载帧。

| 固定项 | 执行绑定 |
|---|---|
| 场景、模型、初始状态 | 仍以 V1.1 的 R1650 `centered_004` 为候选。冻结场景与资产、模型及相机标定、初始 `qpos/qvel/ctrl`、物体位姿和 50 mm 开口请求；三轮不得混用 R1661/B 的初始位置或 R1657 的初始开口。核对同一物理步长（历史候选 2 ms）、MuJoCo 版本、时钟与节拍模式。参照 [R1650 计划](</home/zhuyupei/ssd_data/实验记录/Robot-Controller/maintenance/simulation_supplement_completion_20261109T041430Z/link_r1648/experiments/observer32_full_r1650/plan.json>) 和 [上次生效配置](</home/zhuyupei/ssd_data/实验记录/Robot-Controller/maintenance/simulation_supplement_completion_20261109T041430Z/link_r1648/experiments/observer32_full_r1650/physics/configuration_criteria.json>)。 |
| 任务输入与实际配置 | 固定任务入口及请求参数、目标/初始工作模式、允许读取的场景输入、种子或确定性设置（入口支持时）、传感录制和压力配置、参数/依赖/模型/资格文件、CPU 分配、窗口负载、连接策略、现有各项期限及源码 SHA256。核对每轮实际加载的参数与回执，相同身份配置用同一哈希，只允许当轮 ID、时间及路径等运行标识变化。由原算法和控制器生成运动；轨迹、阶段、控制反馈、CUDA 请求次数与耗时可不同，分别记录，不用轨迹回放或相同输出作为准入条件。 |
| 计时范围 | 算法、录制及 CUDA 与测量共同运行，其竞争或等待可能间接影响本指标。每帧的起点仍是 Ubuntu 状态字节准备完成、请求发布前；终点仍是 Ubuntu 完成 RGB-D 解码和身份/像素校验。无需等算法消费、CUDA 推理、传感父进程交接或 ACK 才停止计时。本验收不判定算法、抓取、提升或真机通过。 |

正式入口按冻结图参数选源节拍：`/camera/publish_fps` 优先于 `/camera/fps`，以 worker 生效回执确认；历史 R1650/R1661 的 15 源 Hz 不是墙钟交付率。不得以 YAML 的 20 Hz 声明、5 Hz 诊断路径或独立历史回放替代正式负载。

## 每轮就绪、首帧和 T0

所有就绪项都须针对该轮同一运行、场景及会话。用 Ubuntu 的真实单调时钟记录正式任务入口启动 `launch_ns`、各项被观测确认的时刻，以及首次确认全部条件同时满足的 `ready_ns`。如在此之前激活渲染或 CUDA 会话，另存激活时间，不混入正式任务启动耗时。不同进程只能在确认同一 Ubuntu 单调时钟域后对齐；不相减 Windows 时间点。就绪是验收标记，不增加放行门控、等待、重试或变更启动顺序。

| 就绪条件 | 可核对的证据 |
|---|---|
| 算法图 | 隔离图进程对原 `initialize` 成功应答，`production_graph_process/startup_readiness.json` 为 `ready=true`，且实际图配置、模型、原生规划器及闭合阶段资格与当轮清单一致。[初始化与回执](graph_process.py#L164) |
| 传感进程与录制 | 当轮 `record_sensor_stream=true`、实际采样配置和传感进程运行记录均匹配；原始传感流已成功录入同一份引导包，`public_sensor_stream/frames.jsonl` 有可核对的有效条目；若计划开启深度扰动，另核对派生流，不拿派生帧替代渲染回包。输出路径与 SSD 绑定有效。仅有进程、目录或参数不足以确认。[传感进程配置](sensor_process.py#L118) · [原始及派生录制](live_telemetry.py#L193) |
| CUDA | 当轮 CUDA broker 单一 worker 注册符合运行时、模型和协议绑定；真实模型已加载、CUDA 可用、无 CPU 回退。原客户端资格往返通过并能与该轮 CUDA 会话和 worker 对齐；算法图 `channel_bound` 与当轮 `run_id` 一致，Ubuntu 留存当时匹配且符合原时效的 `ready` 心跳原件、摘要和本机接收时刻。图初始化成功、注册或最终状态文件都不能替代这些证据；不为验收另加窗口内推理。 [注册校验](gpu_broker.py#L70) · [图内通道及心跳校验](gpu_channel.py#L24) · [原资格调度](gpu_registration_dispatch.py#L110) |
| Windows R5 | 正式 R5 启动身份及四文件哈希与 V1.1 回执和本轮注册相符，broker `worker_registration.json`、同会话的原时效 `ready` 及运行时 renderer 报告匹配。检查 GPU renderer、无 CPU 回退、零步进与零步进尝试。实际场景绑定及载入由相同模型/场景哈希的引导帧成功回包和 Ubuntu 校验确认；只有注册不能证明场景已载入。 [渲染注册](render_broker.py#L40) · [场景加载](windows_render_worker.py#L209) |
| 启动交接 | 当轮引导帧、图、相机、CUDA、Windows R5 已对齐；原 `publication_ready.json` 及 `measurement_release.json` 对应同一运行，并保存 `physics_started`、实际首步及停止/排空证据。文件存在并不证明已执行真实步进。 [显示发布及放行](a_physics_run.py#L564) · [放行后的物理入口](a_physics_worker.py#L679) |

1. **引导帧不作起点。** 现有代码先渲染零步进引导帧（通常 `frame_index=0`），才用相机包初始化图。保留其完整校验、录制和耗时，但不纳入交付或温态延迟，不把它与首个实步帧混称为「帧 0」。[引导帧和图初始化](a_physics_worker.py#L620)
2. **预定首帧。** 在原放行、同轮就绪已被确认的情况下，锁定正式物理推进后**第一个按原源节拍应采集的非引导格点**，在知道 RGB-D 结果之前登记其机会 ID。用真实 `mj_step` 步号大于 0、首次跨格点的单调时间及原始源时间，关联同一帧的请求、状态 SHA256 和校验回执；不以帧号、显示 `sequence` 或时间戳单项推断。该格点第一份且唯一的有效回包在原期限内通过 Ubuntu 解码、身份及像素校验时，取原 `received_monotonic_ns` 为唯一 `T0`。其帧身份和耗时单列；后续不以迟到的 ACK 或算法消费时间改变 `T0`。现有 15 源 Hz、2 ms 候选的首个正格点通常在源时间约 0.068 秒的状态上采集，不把这个数或 `frame_index=1` 当成判断条件。历史 R1661 的 [图消费日志](</home/zhuyupei/ssd_data/实验记录/Robot-Controller/maintenance/simulation_supplement_completion_20261109T041430Z/link_r1659/experiments/observer32_withheld_B_r1661/physics/production_graph/sensor_delivery.jsonl:6>) 也表明首个实步 RGB-D 可以已通过渲染校验、但尚未满足算法图的反馈配对；两者分开报告。
3. **启动与异常归类。** 报告 `ready_ns − launch_ns`、`T0 − ready_ns`、首帧完整链路耗时，分别保留引导帧、物理放行和首个实步时间。启动前清单写明原登记/启动/运行/首帧请求期限，沿用原限值；首帧未发出时以原进度/运行期限和终止事件判断。未就绪、引导帧失败、正式步进在就绪确认前发生、预定首个实步机会未发布/超时/校验失败：该轮未通过且无 `T0`，不搜索后续有效帧。已建立 `T0` 后，断流、重启、超时或提前结束留在原窗口并判该轮未通过，不复位计时、不补跑替换。缺证据而无法定性时标为证据不足，有明确失败证据仍保留原失败原因及退出码。

## 两个时钟、三个统计口径

所有窗口均固定为同一 `T0` 后 60 秒。三轮分别判定，失败不剔除，不合并样本判过。引导帧及确定 `T0` 的首个实步帧都不计入温态样本或有效交付。

| 判定项 | 保留的计数和门限 |
|---|---|
| 温态完整链路延迟 | 按 Ubuntu 状态字节准备完成的时刻归入 `[T0, T0+60s)`。窗口内发起、窗口后但在原期限内有效校验的帧仍计入延迟。每轮至少 **900 条有效温态延迟样本**；直接从逐帧总延迟按排序秩 `q×(N−1)` 线性插值计算 p50/p95，p95 **≤ 未取整的 `1000/15 ms`**，另报按同一门限计算的超限帧数。ACK 单列；不相加各段 p95、不跨台机器相减。 |
| 墙钟有效交付 | 按 Ubuntu 校验完成时刻计入 `(T0, T0+60s]`，只数身份唯一的有效新帧。每轮至少 **900** 帧，固定六个 `(T0+10k 秒, T0+10(k+1) 秒]` 子窗各至少 **150** 帧。报告各窗帧数、相邻交付的最大间隔和窗口边界空档。无独立间隔门限，合格描述仅为「满足 10 秒分段交付率」。 |
| 源时钟应采集分母 | 冻结仿真源周期、原点和原有边界规则。按真实 `mj_step` 跨过的每个格点生成唯一 `(session_id, run_id, cycle, slot_index)`，登记源时间、步号和首次跨过时的 Ubuntu 单调时间。已跨过但因上帧占用或停机未发布的仍在分母；没跨过的未来格点不补造，源时钟停滞造成的缺口由墙钟交付判定。按机会 ID 逐级对账应采集、发布、回包、校验。重复、乱序、校验失败、超时、断流、重启或未发布等完整性异常须为 **0**；不能以显示序号跳号判断丢帧。 |

完整性主表按首次跨格点的 Ubuntu 单调时间归入 `[T0, T0+60s)`，不按实际发布移窗。若首个实步帧在途时已跨过后继格点，后继格点另记为跨入窗口的待办机会，须一并完成完整性对账；不能因其在 `T0` 前到期而漏掉未发布。只在原期限内追踪窗口所涉机会的结局，不把窗口以外完成的帧补入交付计数。分母不从请求或回包数量倒推；日志缺失、溢出或身份不明，标为证据不足，不得宣称通过。

## 待确认项与证据缺口

1. **固定启动清单。** 确认选用 R1650 的场景、初态与实际图/传感压力配置，冻结任务输入、实际算法/CUDA/查看器负载、正式源码/模型/运行时与各原期限。确认现有正式任务与原预算能覆盖从首个实步帧起的完整 60 秒；如任务或服务按原条件提前退出，如实交付该结果，不延长运行、不强行续帧。实跑还须核对新会话实际生效配置、资格、R5 GPU renderer 和零步进；历史档案不能代替。
2. **可复算的就绪和首帧证据。** 现有记录提供 [R1661 的图初始化回执](</home/zhuyupei/ssd_data/实验记录/Robot-Controller/maintenance/simulation_supplement_completion_20261109T041430Z/link_r1659/experiments/observer32_withheld_B_r1661/physics/production_graph_process/startup_readiness.json>)、[CUDA 资格结果](</home/zhuyupei/ssd_data/实验记录/Robot-Controller/maintenance/simulation_supplement_completion_20261109T041430Z/link_r1659/registration_dispatch/results.json>)、[R5 注册](</home/zhuyupei/ssd_data/实验记录/Robot-Controller/maintenance/simulation_supplement_completion_20261109T041430Z/render_task_r1660/broker/worker_registration.json>) 和 [首个实步帧的消费回执](</home/zhuyupei/ssd_data/实验记录/Robot-Controller/maintenance/simulation_supplement_completion_20261109T041430Z/link_r1659/experiments/observer32_withheld_B_r1661/physics/render_channel/000001/consumed.json>)，但缺少同一 Ubuntu 单调时钟下的一次性就绪确认，以及预定首格点到实步/帧身份的完整登记。后续须冻结上述证据的记录和对齐方式；不能用历史事件拼成新轮就绪。
3. **两个最小采点仍未实施。** 保留 V1.1 的方案：分别记录状态字节就绪的单调纳秒时间、源格点机会及其结局，关联现有校验终点；就绪标记和实步关联共用同一证据设计。使用定容内存缓冲，热路径不增加同步落盘或网络；封口保存原失败原因、计数和哈希。现有流水线的 `created_monotonic_ns` 来自较早的状态冻结前时间，不能替代验收起点；现有仅成功回执不能证明完整分母。R5 没有的分段仍标为未测，不借用 R1676 数据、不要求为此改 Windows 源码。

本轮仅另存方案；未实施采点、未改正式服务或参数、未执行验收、未重跑旧会话、未启动物理、未连接真机。
