# 只读性能复核

本目录的 `analysis.json` 来自已有 A1394 和 1446 记录，提取脚本为 `extract_analysis.py`。没有启动测试、物理或服务，也没有改当前源码。

1446 的 8 对实际冻结帧中，公共与派生 NPZ 写入总耗时的比值中位数为 0.828031，组件耗时下降 17.20%；NPZ 大小比值中位数为 2.03856，超过原 1.50 磁盘门限。完整性通过不等于原全部门槛通过，原 `all_passed=false` 必须保留。

A1394 共 3079 帧，公共与派生记录/验证累计 149.11348 秒，整个物理任务墙时为 741.30136 秒。若组件比值能转移，并假设每秒记录节省都移除关键路径的一秒，估计节省 25.64283 秒，占全任务 3.459%，墙时约 715.66 秒，RTF 约 0.277→0.287。这是情景估算，异步重叠、调度和算法轨迹变化会使实际收益不同。8 个样本的绝对单帧耗时差投影为约 31.91 秒，样本和历史任务负载不同，不能拿这个值当实测全任务收益。

新增策略没有再调用一次 `load_packet` 或再次解压 NPZ。它复用原有读回数组做键序、dtype、shape、C 顺序字节和元数据相等比较；每个逻辑包新增一次 NPZ 的 SHA256 读取及审计事件。字节比较会临时构造输入/读回数组的 bytes，每包约 3.19 MB；不是零成本。1446 的 append 计时已包含这些成本。未减少原读回和门控。

三个同步 graph RPC 每个物理步仍都存在，且已经采用 direct single-owner pipe。A1394 合计 307873 次、351.74207 秒，其中发送 38.717 秒、等待/读取 311.45879 秒。子主线程对应处理 126.05988 秒墙时/76.68558 秒 CPU，回复 94.27166 秒墙时/23.06535 秒 CPU。父等待包含子工作、调度、帧解析等，不能叫纯通信或网络延时；这些计数和 worker/controller/capture 计数存在嵌套，不能相加为总墙时。

比继续优化小记录更值得做的一个有限变量是：在同样 8 个 CPU 内，将 physics4/graph2/prediction2 改为 physics2/graph4/prediction2。365 个实际推进区间共 737.466 秒中，world+sensor 平均 0.725 核、P95 0.877 核、2 秒窗最大 0.930 核，累计线程 runqueue 1.914 秒；graph+perception 平均 0.790 核、P95 1.358 核、最大 1.593 核，累计线程 runqueue 524.684 秒。prediction 平均 0.037 核但峰值 1.168 核，保留其两核预约。这支持从明显空余的一侧调配资源做一次对照，不能证明将更快：graph 没有持续跑满两核；2 秒样本掩盖毫秒突发和 GIL；runqueue 在线程间重叠；原采样只跟踪指定 Python 进程，没有覆盖 native MoveIt 子进程和 VMware 主机调度。

本候选保留同步 next/commit/update 的所有权和每步检查。不能把 commit 合并到 `mj_step` 之后，也不把仍需检验的调度推断写成根因。

固定输入与测量入口：

- 1446 原 8 帧引用在 `sensor_codec_benchmark_r1446/criteria.json`：0、449、450、451、1000、1500、2500、3077，含原始/派生 NPZ 和 metadata SHA；不再搜索压缩参数。
- 后续完整对照沿用 A1394 的初始场景、世界、种子、物理参数、速度、故障注入和原算法来源，保持上一因素的 codec 选择一致；只变角色分配。每次完整任务仍有新的仿真 epoch，不将不同规划路径冒充完全相同工作量。
- 原 `production_graph_process/parent_results.json` 的 `synchronous_ipc_wall` 测量 send、wait/read、validation。
- 原 `child_results.json.operation_costs` 的 active_action/other 分组测量操作与回复的墙时/线程 CPU。
- 原 `worker_results.json` 的 controller、step、observation、serialization、publication、graph 及 RGB-D owner_wait/capture 指标继续保存，注明嵌套。
- 当前采样器需补全 owned cgroup 下 native 子进程及实际每线程 CPU 亲和性，再比较相同物理步/阶段窗口的 CPU、runqueue 和全任务墙时；可选的高频窗口必须有固定短时上限。
- 所有完整链路检查保持；记录实际步数、轨迹、控制和接触变化。GIL 1→0.1ms 在旧 705/710 已尝试，旧结果停于真实时间截止，不能将该变量冒充未试过的新优化。
