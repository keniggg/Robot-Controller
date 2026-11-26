# 正式仿真 RGB-D 链路 15 Hz 验收｜冻结版 V1.1

状态：方案及原门限已冻结，已补入 Windows 正式 R5 回执和 Ubuntu 待批准的最小采点设计。执行前置条件尚未齐备，未实施采点。上一版 [V1](FORMAL_RGBD_15HZ_ACCEPTANCE_V1.md) 独立保留。

基线：[R1676 独立历史渲染归档](</home/zhuyupei/ssd_data/实验记录/Robot-Controller/maintenance/simulation_supplement_completion_20261109T041430Z/r1676_history_render_archive_summary.md>)，入口已核对，120/120 帧匹配、物理步进为零，温态 p95 为 62.87 ms。这是历史状态回放结果，不能作为正式链路持续交付或抓取通过的依据。

## 范围与拟用配置

- Ubuntu 使用正式仿真入口 [a_physics_run.py](a_physics_run.py)，由隔离的物理 worker 执行 MuJoCo 步进、生成源时间戳，发布状态并接收及校验 RGB-D。正式渲染通道和 broker 参与；独立历史端点 8771 和最高 5 Hz 的诊断路径均不用于验收。
- Windows 使用正式 R5 worker，计划以原生 MuJoCo 3.2.3 和 RTX 4070 Laptop GPU 按真实仿真状态渲染及回传虚拟 RGB-D。Windows 不发运动指令，物理步进和被拦截的步进尝试均须为 0。
- 三轮使用同一预先绑定的场景、模型、初始状态和仿真运动输入。固定 8766 查看器的后台负载；8769 CUDA 监听器保留空闲，查看器帧率、CUDA 推理与竞争负载、算法消费、补视决策、抓取及抬升另行验收。如果正式入口必须启用算法图才能维持采集，执行前须绑定并披露该后台负载；不改变本阶段的计时终点。
- 历史可比配置：同源 A 模型 SHA256 为 `2f7b9f6f3d5226adaa7f3b6eb83c9042592a870ecafd141da13bc647f7a808ea`。R1650、R1661 实跑使用 MuJoCo 3.2.3、2 ms 步长、`time_scale=1.0`、`task_clock=physics`、进程 RGB-D 流水线。R1661 的实际回包为 `left_delta_planes_zlib1_v1`，正式任务会话使用 `source_time_functional_30s_v1` 暖帧传输期限。这个历史功能期限、R1676 独立会话的期限和本方案的 66.67 ms 延迟门限是不同项；本轮不变更任何期限或配置。

### Windows 正式 R5 回执

据本轮 Windows 本机回执，实际入口为 `E:\Mujoco\GpuRgbdRenderer\r5-functional30\windows_render_worker.py --run --watch`，进程命令行与启动记录一致。使用 Windows 原生 64 位 Python 3.12.10、MuJoCo 3.2.3；不是 R1676 独立计时入口。Ubuntu 仅用本地 [R5 审核回执](</home/zhuyupei/ssd_data/实验记录/Robot-Controller/maintenance/simulation_supplement_completion_20261109T041430Z/windows_review_receipt_r1235/R5_READY_FOR_UBUNTU.md>) 和 [R1660 正式渲染会话绑定](</home/zhuyupei/ssd_data/实验记录/Robot-Controller/maintenance/simulation_supplement_completion_20261109T041430Z/render_task_r1660/session.json:90>) 对照，四项均一致：

| Windows 本机文件 | SHA256 |
|---|---|
| `windows_render_worker.py`（启动脚本） | `c1b6496b3aab727f75c18c6738545fa64d0d268270005ec28b23c736c4c9c847` |
| `render_wire.py` | `8738cc49ac93df104d1b7d841eabe30a342ece03f2f16bc5e9a11f101beb62dc` |
| `render_state.py` | `bd1676668fe9cdf2c5f1e93dfd9a4cd789f3dcaf6c60411ec1b6721532a08910` |
| `gpu_wire.py` | `f3dbce43aff4dfe2b7e8474e33634d70e211d92626513b19bffbcb2fa908ac48` |

正式 worker 已有 [render_sec、encode_sec](windows_render_worker.py#L134)：前者包含状态恢复、渲染/读回及状态核对，不代表纯 GPU 耗时。**未测**：独立状态恢复耗时、逐帧 `/next`、`/result` 提交和 ACK 的分段时间戳；失败快照的阶段名称不等于逐帧采点。不能以 R1676 独立入口的分段结果补齐。本次身份回执未实测 GPU renderer、物理步数或交付频率；留待正式执行证据确认。此项本机身份已回执，正式运行时仍须把实际注册、入口和四份源码与当轮绑定。

## 窗口、对账与通过条件

每轮单独绑定运行与会话，三轮串行。所有验收窗口使用同一台 Ubuntu 的真实单调时钟，以帧 0 完成 Ubuntu RGB-D 解码与校验的纳秒时间为 `T0`。帧 0 须完整通过身份及数据校验，单列耗时，从两项温态统计中显式排除。不得把 `T0` 移到物理启动或等待结束之后，也不得删慢帧、延窗凑数或丢弃失败轮次。

| 指标 | 纳入窗口和条件 |
|---|---|
| 温态完整链路延迟 | 按请求计时起点归入 `[T0, T0+60s)`。起点为状态字节准备完成、请求发布前；终点为 Ubuntu 读回、解码并校验 RGB-D 完成。窗口内发起、窗口后在原期限内校验通过的帧仍计入延迟。每轮至少 900 条有效温态延迟样本。直接从逐帧总延迟以排序秩 `q×(N−1)` 线性插值算 p50/p95；p95 须不超过精确的 `1000/15 ms`，另报按同一门限计算的超限帧数。按纳秒比较可用 `15 × p95_ns ≤ 1,000,000,000`。 |
| 墙钟有效交付 | 按 Ubuntu 校验完成时刻归入 `(T0, T0+60s]`，只计身份唯一且通过校验的新帧。每轮至少 900 帧，频率为有效帧数除以 60 秒。子窗口为 `(T0+10k 秒, T0+10(k+1) 秒]`，`k=0…5`，每窗至少 150 帧。左端不计，右端只计入该窗。逐窗报告计数，另列窗口内相邻有效帧最大交付间隔及首尾边界空档。本版无独立间隔门限，结论只写「满足 10 秒分段交付率」，不写「每帧间隔均满足 15 Hz」。 |
| 交付完整性 | 每轮须零交付完整性异常。按冻结采集计划或覆盖所有应触发机会的触发日志，在看到回包结果之前确定分母，逐项对账「应采集 → 已发布 → 已回包 → 已校验」。应触发机会以计划应到时刻或触发前的 Ubuntu 单调时刻纳入 `[T0, T0+60s)`；不能用稍后发布的时刻代替。按采样格点或触发 ID 一对一匹配；前一帧占用、队列阻塞、失败等导致的未发布机会继续留在分母，保留原因。源 `sequence` 跳号只作线索，不能单独认定丢帧；不以已发布或已接收帧作分母。丢帧、重复、乱序、校验失败、超时、断流或重启均属异常；重复回包不补计。中断或未满 60 秒保留为未通过，分母或必要采点无法核实则标为证据不足。 |

三轮各自同时满足三项才可通过。ACK 在校验终点之后单列。Windows 分段只用本机单调钟，按帧身份关联，不跨主机相减、不相加各阶段 p95。传输中止或在期限内未校验成功的请求留在失败和完整性分母中，不伪造其总延迟。

## Ubuntu 只读核对结果

| 证据层 | 已确认 |
|---|---|
| 配置声明与覆盖顺序 | [camera.yaml](../src/alicia_flexible_grasp_supervisor/config/camera.yaml#L14) 与 [rgb_dataset_camera.yaml](../src/alicia_flexible_grasp_supervisor/config/rgb_dataset_camera.yaml#L8) 声明 `publish_fps: 20`。正式仿真 [入口](a_physics_run.py#L454) 将隔离参数及 `--production-graph-config`、渲染会话、传感流水线、录制等参数传给 worker；[worker](a_physics_worker.py#L473) 直接读取该 JSON 的 `parameters`，以 `/camera/publish_fps` 为采集节拍，缺失时取 `/camera/fps`（当前配置仍需有 `/camera/fps` 键）。有图配置时诊断频率覆盖被拒绝；从当前源码 YAML 到历史计划的推导不等于启动时重新加载 YAML。[算法图](production_sensor_graph.py#L132) 在冻结参数副本上用实际虚拟包覆盖成像、内参与手眼等，不回写已选采集节拍。 |
| 历史实跑生效配置 | R1661 的 [启动记录](</home/zhuyupei/ssd_data/实验记录/Robot-Controller/maintenance/simulation_supplement_completion_20261109T041430Z/runtime_review_r1661/snapshots/command.json:99>)、[worker 生效配置](</home/zhuyupei/ssd_data/实验记录/Robot-Controller/maintenance/simulation_supplement_completion_20261109T041430Z/runtime_review_r1661/snapshots/configuration_criteria.json:187>) 和 [冻结参数](</home/zhuyupei/ssd_data/实验记录/Robot-Controller/maintenance/simulation_supplement_completion_20261109T041430Z/simulation_speed_parameters_r1192/derived_parameters.json:298>) 一致：`/camera/fps=15`、`/camera/publish_fps=15.0`，冻结参数 SHA256 为 `d5a5bb408c3d9c2824f69ac1a1f7d620f947ea811d9a87ea9684c9dfb01c7802`。管线按仿真 `data.time` 到达格点触发，和 25 Hz 显示发布是不同节拍。R1650 的 worker 配置也加载同一冻结文件。以上只证明历史进程的生效配置。 |
| 历史实测节拍 | 对 [R1650 校验回执](</home/zhuyupei/ssd_data/实验记录/Robot-Controller/maintenance/simulation_supplement_completion_20261109T041430Z/link_r1648/experiments/observer32_full_r1650/physics/render_channel/events.jsonl>) 和 [R1661 校验回执](</home/zhuyupei/ssd_data/实验记录/Robot-Controller/maintenance/simulation_supplement_completion_20261109T041430Z/link_r1659/experiments/observer32_withheld_B_r1661/physics/render_channel/events.jsonl>) 排除帧 0 后，分别得到 3,143 和 2,041 条回执。以同一时间域的 `(N−1)/(末帧时间−首帧时间)` 复算：原始源时间约为 15.00 Hz；以 Ubuntu `received_monotonic_ns` 算墙钟交付约为 **3.94 Hz／4.58 Hz**。这是历史暖帧首尾区间的描述，未按本方案运行三轮，不是新验收成绩。 |
| 起点 | [render_channel.py](render_channel.py#L83) 已在 `state_bytes(state)` 完成后、发布前取本机单调钟 `now`。同步路径将其写入 `request.json.created_monotonic_ns`，满足 R1676 起点。正式实跑的流水线在 [冻结状态前](pipelined_rgbd.py#L97) 取 `capture_monotonic_ns`，[传感子进程](sensor_process.py#L291) 将它传入渲染通道；该值覆盖 `created_monotonic_ns`，并决定原运行期限。符合验收口径的 `now` 已在代码中取样，但没有独立保留为流水线逐帧证据。 |
| 终点 | [render_channel.py](render_channel.py#L104) 读取响应并通过 `validate_reply` 的身份和像素校验后，立即记录 `received_monotonic_ns`，写入 `consumed.json` 和逐帧回执，符合 R1676 终点。它早于 broker 写出 ACK、传感进程向父进程交接和算法消费；这些时间不拼入本指标。 |

### 三轮拟固定负载（执行绑定未完成）

| 项目 | 三轮共同候选与证据边界 |
|---|---|
| 场景与模型 | 提议固定 R1650 的 `centered_004` 场景，和 [R1657 原始状态清单](</home/zhuyupei/ssd_data/实验记录/Robot-Controller/maintenance/simulation_supplement_completion_20261109T041430Z/render_states_r874/historical_inputs.json>) 同源。绑定 A 静态输入、矩形盒 `world.json`、`centered_004/results.json`、`mimic_adjacent_implicit` 和生成模型及资产清单；历史输入及哈希见 [R1650 计划](</home/zhuyupei/ssd_data/实验记录/Robot-Controller/maintenance/simulation_supplement_completion_20261109T041430Z/link_r1648/experiments/observer32_full_r1650/plan.json>) 和 [场景清单](</home/zhuyupei/ssd_data/实验记录/Robot-Controller/maintenance/simulation_supplement_completion_20261109T041430Z/link_r1648/experiments/observer32_full_r1650/physics/scene/manifest.json>)。R1661 是 B 初始位姿的对照证据，三轮不可混用。 |
| 初始状态、成像和步进 | 以 [R1650 生效配置](</home/zhuyupei/ssd_data/实验记录/Robot-Controller/maintenance/simulation_supplement_completion_20261109T041430Z/link_r1648/experiments/observer32_full_r1650/physics/configuration_criteria.json>) 的 `initial_qpos/qvel/ctrl`、夹爪 50 mm 请求、物体姿态、标定来源为候选；相机为使用存档安装外参的理想虚拟相机。R1657 历史状态的初始夹爪请求为 45 mm，只证明场景同源，不混用其初态。三轮保持 MuJoCo 3.2.3、2 ms、`--pace` / `time_scale=1.0`；任务时钟与墙钟埋点分离。启动前需用同一命令模板和哈希绑定以上输入；每轮才产生独立运行/会话 ID。 |
| 运动输入、算法和录制 | 预定三轮同一运动输入，**待确认具体的控制输入文件或既有入口**；须由 Ubuntu 按原控制链推进，不用回放画面、改写物理状态或假反馈。R1650/R1661 真实任务运动来自算法图及原控制器，没有固定轨迹输入；均加载传感流录制和冻结深度扰动，扰动派生帧与渲染原帧不同。正式流水线必须保留 `--telemetry-rgbd --pipelined-rgbd --process-rgbd --record-sensor-stream` 对应的实跑负载及原始传感流证据；最终是否有现行可用的、符合固定运动目标的算法消费和传感压力配置，仍待确认。 |
| 查看器与 CUDA | 8766 维持同一查看器运行状态、窗口、渲染负载及实际订阅路径，不重启；相同 PID 并不证明负载相同。[正式入口](a_physics_run.py#L564) 在物理放行前发布场景包并切换本次显示指针。检测窗口、订阅及机器后台负载待执行前记录。V1.1 要求 8769 监听器空闲且无推理请求；R1650/R1661 当时绑定了 CUDA 通道，不能当空闲样本。不得静默启用推理、改用其他后端或绕开原入口校验。 |

## 待批准：Ubuntu 最小采点与应采集台账

1. **单帧延迟采点。** 在隔离的 Ubuntu 渲染消费者 [现有 `state_bytes(state)` 返回处](render_channel.py#L83) 复用紧随其后的 `time.monotonic_ns()`，独立记为 `state_bytes_ready_monotonic_ns`。状态字节就绪之后的摘要、请求准备、发布和排队仍落在验收区间内。用既有 `validate_reply` 返回后的 `received_monotonic_ns` 作 `rgbd_validated_monotonic_ns` 并关联 `consumed.json`。关联键为 `session_id/run_id/cycle/frame_index/sequence/stamp_ns`，核对 `scene_sha256/model_sha256/state_sha256/pixels_sha256`；只有后续阶段才知道的字段分阶段填入，不为诊断重复计算状态或像素哈希。若状态字节未产生、请求未发布或未通过校验，保留已观测边界及失败原因，缺失端点留空，不造延迟值。原来从状态冻结前开始的 `capture_monotonic_ns`、线上 `created_monotonic_ns`、原期限、请求/响应/消费回执字段及 ACK 均保持原样；ACK 单列。
2. **应采集计划和机会编号。** 冻结 `sample_hz`、源周期原点、步长和现有浮点边界规则，只按 Ubuntu 真实物理源时钟的格点 `k / sample_hz` 产生采集机会，`k=1,2,…`；`k=0` 是独立首帧。以 `(session_id, run_id, cycle, k)` 作为机会 ID。在物理 owner 的 [真实 `mj_step` 返回后](a_physics_worker.py#L744)、状态检查或相机等待之前，登记本步首次跨过的全部格点，记录格点号、计划源时间、实际源时间、步号和本机 `due_monotonic_ns`。既有到期判断及格点更新见 [pipelined_rgbd.py](pipelined_rgbd.py#L87)，格点记录只观察，不驱动采集。相机在任何 `_collect()` 等待前登记已到期机会的接手与上一帧是否在途；只给既有实际派发分配帧身份。若上一帧阻塞后未派发、一步跨多格仅服务一格、或已达格点后因检查/中断未走到相机，机会照留；关联实际提交或终止原因，无证据的原因标为未知。单纯墙钟经过但物理源没有前进时，不增加未到达的源格点；停顿仍压低墙钟交付，不能用低分母抵消 900/150 帧门限。
3. **逐级对账与边界。** 采集计划的机会按首次跨格点的 Ubuntu `due_monotonic_ns` 纳入 `[T0, T0+60s)`，不按其实际发布时间归窗。相机/显示在同一步重复查询及终止时补发按同一格点核对；同一轮初始化重置不重复登记帧 0，运行中异常重置/换会话保留为异常。按机会 ID 对照实际派发的帧身份，再依原有 `request.json`（原子发布）、broker `/result`（回包已读到并可关联）、`response.json`/`failure.json`（已落地或远端失败）、`consumed.json`（已校验）逐级核对。若既有 broker 证据不能覆盖已收到但拒绝的 `/result`，仅在本次隔离 broker 增加最小的回包/拒绝元数据到同类内存缓冲；短体或无身份的异常单列，不能补作成功帧。边界后只按原期限追踪窗口内机会，不扩窗；是否算交付、是否算延迟各按原窗口独立判断。全程保留启动、放行、停止、原期限排空等状态记录。丢失机会、重复、乱序与失败不得从分母删除，不能用 `sequence` 跳号定性。
4. **低干扰保存与完整性。** 只在事件发生时取样并向各进程专属、预先定容的内存缓冲追加精简元数据；物理 owner、传感消费者和必要时的隔离 broker 各自记录，热路径不新增同步写入、序列化日志、打印、`flush/fsync`、网络或跨进程诊断往返。容量从已冻结的最大步数/帧数和有限事件数预先算定，禁止环形覆盖；溢出只记证据缺失，不改变原流程。由原有停机/封口路径在热路径之外批量保存至已核验 SSD，附各日志计数、首尾格点/物理步、停止原因和哈希；原失败原因与退出码优先。如崩溃、日志缺尾、时钟/帧身份不符或分母无法复算，标为证据不足。无论诊断是否保存成功，原服务行为和门限不变。

## 执行前缺口

1. **Ubuntu：固定负载尚未可执行。** [现有远端入口](a_physics_run.py#L195) 要求单轮 `closure-phase-study`；R1661 的功能传输策略另外要求物理任务时钟和合格的虚拟任务。[闭合预算校验](source_motion_budget.py#L49) 要求算法图、原生规划器、传感流录制、CUDA 通道，还禁止固定轨迹组件、动作阶段和历史 checkpoint 替代任务管理；它不能原样满足 V1.1 的「CUDA 空闲、相同固定运动」。最终启动模板、三轮使用的运动输入、算法负载及其录制/压力配置、连接策略和后台负载均待绑定。没有已知符合该负载的现行入口时单列阻塞，任何范围或入口调整须另议，不属于本采点方案。
2. **Ubuntu：窗口启动可行性。** 原入口在 [帧 0 校验后](a_physics_worker.py#L620) 才初始化算法图、等待显示放行、起算物理节拍，以上等待仍在 V1.1 窗口内。旧回执的 `T0` 到 `physics_started` 分别为 [R1650 54.17 秒](</home/zhuyupei/ssd_data/实验记录/Robot-Controller/maintenance/simulation_supplement_completion_20261109T041430Z/link_r1648/experiments/observer32_full_r1650/physics/events.jsonl>)、[R1661 42.32 秒](</home/zhuyupei/ssd_data/实验记录/Robot-Controller/maintenance/simulation_supplement_completion_20261109T041430Z/link_r1659/experiments/observer32_withheld_B_r1661/physics/events.jsonl>)，不是新测量。按原 15 源 Hz、2 ms、1× `--pace` 推导，第 150 个温态格点最早在物理节拍起算后约 9.998 秒到达，之后还有到验收终点的时间；第 900 个格点同理约 59.998 秒。若启动间隔与边界帧余下链路时间之和超过约 2 ms，原 10 秒/60 秒计数就无法满足。采点不会消除该限制，不移动 `T0`、不改速度或门限。
3. **Ubuntu：采点与分母设计待批准实施。** 终点已留存；验收起点还没逐帧独立留存。现有物理轨迹、格点和回执可复核历史正常区间，但不能证明每个失败或中断前的应采集机会。执行前须能按上述设计复算。未实施前不得声称证据齐备。
4. **Windows：身份已回执，运行性能证据尚未采集。** 仍须在正式轮次绑定实际注册、本机 GPU renderer、零步进/零运动指令证据和帧回执。正式 R5 缺少的本机阶段时间标为未测，不因 Ubuntu 最小采点方案改动 Windows worker；两项验收指标均以 Ubuntu 同机时钟为准。

## 执行时证据责任

- 【Ubuntu Codex】保存入口及 broker 版本/哈希、实际配置、源时钟和步进、场景/相机/运动清单、分母台账、发布与回执、逐帧单调时钟两端点、可观测分段、单列 ACK、失败和可复算的汇总。按已核验的默认 SSD 归档实验数据。
- 【Windows Codex】保存实际启动身份及四文件哈希、运行时版本、GPU renderer/驱动/OpenGL、注册、已有渲染/编码耗时、原始失败日志、零步进、零步进尝试及零运动指令证据；未采的本机时段按回执明确标为未测。
- 【两端各自采集】保留 `session_id`、`run_id`、`frame_index`、`sequence`、`cycle`、原始整数 `stamp_ns` 及场景、模型、状态、像素 SHA256。两端请求或轮询编号分列；按帧身份和原始源时间关联。不具备的分段标为未测。

本轮未执行验收、未重跑历史会话、未启动物理、未连接真机、未修改服务或参数。
