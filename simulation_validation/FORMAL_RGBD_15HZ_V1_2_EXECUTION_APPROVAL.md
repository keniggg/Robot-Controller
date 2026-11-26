# V1.2 正式执行审批清单

**待审批，当前禁止启动。** 只准备本清单及 [三轮完整 argv 和 SHA256 绑定](FORMAL_RGBD_15HZ_V1_2_EXECUTION_APPROVAL.json)。本轮未创建正式运行副本、会话或 SSD 输出目录，未发生产指令或联系 Windows。获批也不跳过下列逐项放行检查；不得改写 [冻结的 V1.2](FORMAL_RGBD_15HZ_ACCEPTANCE_V1_2.md)。

## 已有证据与候选身份

- [安装副本及离线证据](../../v12-observation-offline-nohcyz9i/evidence/README.md)：24 项入口/捕获检查、5 项受控退出、8 项缺证与溢出检查通过，零物理步。现有副本仅供取已审核的文件字节和证据，不能作为正式启动目录。
- 基线 Git HEAD 为 `6c6c9146b78648c36d3ca6935cbb214023e85b56`。实际基线是 [3,250 项逐文件快照](../../v12-observation-offline-nohcyz9i/evidence/source_snapshot.json)，不是仅由 Git HEAD 推断。批准补丁 SHA256 为 `f47588558503e2b8c4efdf4294c61ae5ea75a4f7bf10fd8c2743e4fcc16f1788`；JSON 绑定五个已应用的 Ubuntu 文件、观测包运行源码及未改动的协议/IPC 文件。当前只读复核了离线索引、补丁后源码和原五文件哈希。
- 历史 R1650/R1661 命令、生效配置和 Windows R5 回执是配置依据。历史会话用了暖帧 30 s，不能复用或用来证明当前 2 s。R1650 首个实步帧历史耗时 3.514 s；若重现该耗时，首先触发的是单帧超时。以旧锚点回算的 186／247 帧也只说明历史负载远未达到门限。详见 [先前预算核对](FORMAL_RGBD_15HZ_V1_2_PREFLIGHT.md)。

## 获批后拟执行方式

1. 按已审核的隔离字节建立**新的完整隔离运行根** `/home/zhuyupei/alicia_wa_full/.worktrees/v12-observation-formal-candidate`，当前不存在。只从离线副本取五个已应用文件及观测包，不重复打补丁、不改原工作树。其余运行输入取哈希可核验的 R1646 依赖，补齐必须的 MuJoCo、bootstrap、产线只读源码、模型/控制器、隔离工具、ROS 生成包及原生规划依赖。禁止以指回正式工作树的符号链接、旧 Catkin 生成包的硬编码导入路径或 `PYTHONPATH` 覆盖拼成运行路径。校验 supervisor、CUDA 资格派发、物理、传感子进程及 broker 的实际 `cwd`、模块来源、生成包、执行文件与读取边界。[隔离根解析](isolation.py#L16) · [子进程导入环境](isolation.py#L116)。
2. 形成新的隔离根 `approval_binding/source_manifest.json` 和可核验的发布清单：绑定候选文件、解释器、模型/资产、生成包、原生二进制及到达采点、传感编码、CPU 分配、感知及生产候选等角色证据。R1646 的绝对路径清单不能证明迁移后的实际导入。感知/生产候选和闭合资格还核对历史绝对路径及已通过的资格记录；若不能获得原校验认可的新路径证据或已另行审阅的等价绑定，**这里停止**。不改校验代码，不改旧资格、不改正式配置。[生产候选路径校验](production_candidate_loader.py#L124) · [感知候选证据](perception_candidate_selection.py#L43) · [资格绑定](closure_phase.py#L265)。
3. 保留 A 场景 `centered_004`、`mimic_adjacent_implicit` 模型、相同资产、内外参、初始 `qpos/qvel/ctrl`、50 mm 开口请求、MuJoCo 3.2.3、2 ms、1× 节拍及 15 Hz 源格点。固定 `unknown / observe_return` 原任务语义、R1192 图配置、冻结深度扰动、算法图、原始及派生传感录制、原生规划和真实 CUDA 负载。保存实际生成的轨迹和预测请求，不指定固定轨迹，不要求三轮轨迹相同。最终以新轮生效配置、实际场景/模型/状态哈希为准，不重放旧时戳、规划 ID 或回包。
4. 先按 JSON 的 CUDA 服务 CLI 开启**新激活**，由它派发唯一 CUDA broker 与同轮资格进程；JSON 的内部 argv 只用于校对回执，不能再次手工启动。使用已审核 R5 kit 和既有证书/访问身份在 8770 开新的隔离渲染会话。只分配本批自己的会话、unit 和新输出，不暂停、重启或接管其他进程。共享 8769 固定入口的激活状态写入是新会话运行数据，只能在获批且无既有占用时由原入口执行。8766 工作负载保留，正式候选只绑定本批隔离指针；当前未证明现有中继可在不改服务的情况下读取它。若无已审核交接方式，不得退回覆盖历史共享 `current.json`，也不能用无人订阅的指针冒充相同负载。

三轮使用同一隔离工作目录和同一新源清单。下表相对路径的根为 `/home/zhuyupei/ssd_data/实验记录/Robot-Controller/maintenance/formal_rgbd_v1_2_batch01`，目前未创建。各轮完整 argv（包含全部冻结负载参数）在同一 [命令清单](FORMAL_RGBD_15HZ_V1_2_EXECUTION_APPROVAL.json)。

| 轮次 | 拟启动入口与 unit | 独立输出 |
|---|---|---|
| 01 | `gpu_session_service start` → `render_broker run`（`simulation-render-v12-round-01.service`）→ 核验后 `a_physics_run run`（`simulation-physics-v12-round-01.service`） | `formal_rgbd_v12_round_01/{cuda,render}`；任务为该轮 `cuda/experiments/formal_rgbd_v12_round_01` |
| 02 | 同入口，第 02 轮 render/physics unit；第 01 轮退出且证据已归档后才可逐项检查 | `formal_rgbd_v12_round_02/{cuda,render}`；任务为该轮 `cuda/experiments/formal_rgbd_v12_round_02` |
| 03 | 同入口，第 03 轮 render/physics unit；第 02 轮退出且证据已归档后才可逐项检查 | `formal_rgbd_v12_round_03/{cuda,render}`；任务为该轮 `cuda/experiments/formal_rgbd_v12_round_03` |

所有入口使用 `/usr/bin/python3 -B -m simulation_validation.<模块>`，通过原隔离流程落到 `a_physics_worker`。JSON 预置隔离工作目录、该批私有发布指针、逐轮输出及源清单路径；其中待验证路径并非可运行凭据。每轮新 `render_session_id`、`cuda_session_id`、`run_id` 和两端注册 worker ID；常驻 Windows watcher PID 可以不变。按 01、02、03 串行，不自动重试或替换失败轮。先核验 SSD 挂载 UUID、可写性、预计三轮证据和封口所需空闲空间、已审核的资源停止线；未获批不改存储或清理，不向系统盘回退。

## 每轮放行与计时

| 阶段 | 必须出示的证据及决策 |
|---|---|
| **建立新会话前** | 有本清单单独的执行授权，隔离运行根及实际 `source_manifest` 哈希已封定；路径限定的资格和资源/显示绑定已验证，确认新目录与端口/unit 归属且无冲突。任何一项证据缺失，不运行入口。 |
| **启动正式任务前** | 同轮 CUDA 已注册，原协议真实资格通过且运行时/模型一致；R5 已注册，入口及四文件 SHA256、运行时、GPU、零步进预期及场景资格符合。当轮渲染 `session.json` 必须**没有 `transport_policy` 字段**；按实际冻结 Ubuntu 和 Windows 协议同查默认 `frame_index=0 → 120 s`、`frame_index≥1 → 2 s`。保留历史巡检两 broker 都有 **超过 1,700 s** 实际余量；不以配置的会话总长、watcher PID 或旧会话回执代替。保守证据证明覆盖不足或无法确认，记录各端原始原因，不放行。 |
| **就绪及第一个实步应采集机会** | 同轮原算法图、有效首帧录制、CUDA/R5 当时身份和时效、场景/模型及原 release 齐备，记录全部就绪时点。真实物理步首次跨过原格点即锁定机会；关联步号、格点、时戳与唯一帧身份。每个实步请求都检查原件 `deadline_monotonic_ns - created_monotonic_ns == 2,000,000,000`，引导帧另核验 120 s；声明默认值不能代替实证。首个锁定帧在原期限内完成 Ubuntu 读回、解码和校验，才记录唯一 `T0`。观测不是调度开关；原放行代码不能事后等待新观测，若审批要求客观上无法在相应阶段核实，禁止声称放行或补建起点。 |
| **建立 T0 后的预算复核** | 使用各端本机起算和真实剩余量：Ubuntu 8770 从 `Store` 创建时、CUDA 从 broker 内部定截止时起算，Windows R5 从处理本次激活开始，CUDA bridge/WSL 按本机激活原起点。不能用监听记录 UTC 冒充更早的准确起点，也不能跨机器相减。能实测时保留单调原件；不能直读时仅可用经审阅的**保守下界**（证明它起得更早且在同机同钟域，例如实际 service 起动时刻下界），否则不放行。证明物理/任务额度能覆盖 `T0+60s`，渲染及收尾链路留到各原请求最晚截止（保守上界 `T0+62s`），封口另留原上限内的空间和时间。确认 360 源秒内留足新源格点、5,402 总槽至少能容纳引导和锚定帧另加 900 个唯一有效温态帧；更多在途或不重合集合按实扣，CUDA 资格也占原 32 次额度。一次核对证明**容量**，不证明 900 帧将实现。已开始后若不能证实续行条件，不延长原预算、不改窗口、不放行下一轮；保留当轮真实停止及结果。 |
| **收尾与判定** | 交付 `(T0,T0+60s]`、六段各至少 150 帧、总交付至少 900 帧；温态延迟按起点 `[T0,T0+60s)`、至少 900 个有效样本、p95 ≤ 精确的 `1000/15 ms`；零完整性异常。引导、锚定帧及 ACK 排除，跨窗但按自身原期限校验的仅入延迟，不增加交付。原 2 s 的起点是冻结前捕获，不改为状态字节就绪。分母只从真实跨源格点账本计算；未跨格点不造机会，已跨却未发布必须记录。报告最大交付间隔和边界空档，不把分段交付率写成每帧都按 15 Hz。 |

原任务墙钟为 1,700 s，含 60 s 封口预留；物理上限 1,640 s 从宿主任务监督器开始，隔离 1,740 s、外层 unit 1,750 s 各自原起点；broker 1,800 s，外层 1,830 s。正式 CUDA 负载的剩余时间也须覆盖交付窗口。原进展/图调用、源时长、模型安全限制和任务自然结束仍可先触发，实际最早者以原始时间点归档。Windows R5 的失败快照有激活余量，但一般注册或帧日志不自带激活单调起算；仍需同轮可审核余量证据。预算的历史定义见 [执行前核对](FORMAL_RGBD_15HZ_V1_2_PREFLIGHT.md#预算核对表)。

**异常口径。** 同轮就绪缺证、时间域无法对齐、封存不全、缺格点/结局或缓冲溢出导致无法复算时，定为「证据不足」，不能用已发布帧补分母、补样或重置窗口。首个锁定实步帧有原始超时或校验失败证据时，当轮未通过，不建立 T0，不顺延。若已确认 T0，断流沿原窗口保留。原失败独立于证据缺口保留；原始日志明确失败时，不允许候选汇总的「证据不足」掩盖它。反之，只是读不到就绪记录时不写成实测未就绪：目前候选某些读取失败会给 `ok=false`，引导帧失败也可能只出现在原失败记录；正式批准前须用离线样例核验**原始结果优先的归类和统计办法**。候选 `measured` 只说明有可计算证据，不等于通过门限。[候选封存和归类](../../v12-observation-offline-nohcyz9i/simulation_validation/v12_observation_candidate/runtime.py#L482)

## 证据存放与剩余阻塞

- **已在本地：** [离线证据索引](../../v12-observation-offline-nohcyz9i/evidence/evidence_index.json)、已批准补丁与原源码快照、历史任务/R5 配置。本清单与命令模板属于准备文档，记录在项目，无执行结果。
- **获批后 Ubuntu：** 固定 SSD 根下，每轮 `release/decision.json` 保存授权引用、源码/实际生效哈希、挂载/预算/起算/放行判断；在任务目录保存 `v12_host_observations.json`，其 `physics/` 保存 owner、consumer 两份封存、原始请求/消费回执、滚动格点及原日志，`render/broker/` 保存 `v12_broker_observations.json` 和注册/退出，`cuda/` 保存当轮资格和实际 CUDA 回执；在同轮 `analysis/` 保存失败/不通过/证据不足结果、V1.2 复算及证据 SHA 索引。标明受控退出与强制杀进程证据边界，不捏造缺失记录。
- **就绪原件：** CUDA 就绪观察须按 SHA 对齐 `physics/gpu_health_snapshots/<sha>.json` 的原始状态。R5 的 `worker_status.json` 会被后续心跳覆盖；候选目前保留摘要、时效与身份。先冻结当时原件或同等可审计证明的保留方式，不能用结束时的文件反推当时状态。
- **获批后 Windows Codex：** 仅按**本批新会话**本地保存 `runtime-r5/<render_session_id>/` 中实际 R5 进程/PID/命令行、启动入口及四份源文件 SHA256、实际 renderer/驱动/Python/MuJoCo、帧/错误与激活剩余预算证据，确认零步进、零被拦截步进尝试、零运动指令。另保存本轮 WSL/bridge/CUDA worker 运行身份、模型/运行时、真实资格/调用及无 CPU 回退。通过已审批方式提供到对应 Ubuntu 轮次 `windows_evidence/`，标记本机原始时间并按同轮身份关联；不得复制凭据。历史回执只作参照。未采到的独立 Windows 阶段仍标未测，不能用单机耗时或 Windows ACK 代替 Ubuntu 终点。
- **阻止执行：** 构建并绑定完整隔离运行根（现仅有离线源码副本）；取得绝对路径限定的实际资格证明并消除 Catkin 混用；确认 8766 私有发布指针的现有合规交接及真实查看器负载；验证离线归类和阈值复算，且能取得各端可审核的真实预算剩余量。上述任一未行通，即使收到本批授权也不启动正式任务。实际注册、剩余时长、帧期限及 Windows 原始证据须在获批后的新轮获取，离线清单不预填、不声称已取得。

本轮只创建审批文档和不可直接执行的命令模板。未部署、不改正式服务或参数、不执行验收、不重跑旧会话、不启动物理、不连接真机。
