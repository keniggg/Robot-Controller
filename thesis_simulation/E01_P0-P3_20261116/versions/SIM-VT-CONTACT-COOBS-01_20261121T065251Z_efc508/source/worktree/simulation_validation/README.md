# 独立仿真验证入口

当前范围是阶段一的历史输入回放。默认命令只读；显式 `run` 也只能在无网络、无真实设备、源码只读的隔离进程内运行。生产部署、ROS 节点和安全门控不在本入口的修改范围内。

```bash
cd /home/zhuyupei/alicia_wa_full/.worktrees/protocol-v3-upgrade
python3 -B -m simulation_validation
```

## 复现当前验收

以下变量只是记录位置，不选择真实 ROS 或 GPU 服务。新运行的输出目录必须不存在；不覆盖旧结果。

```bash
validation_root='/home/zhuyupei/ssd_data/实验记录/Robot-Controller/maintenance/simulation_validation_20261104_r1'
source_manifest="$validation_root/source_manifest_new.json"

# 只读核验与计划
python3 -B -m simulation_validation freeze \
  --production-audit "$validation_root/source_audit/local_before.json"
# 显式保存当前验证代码版本；文件必须不存在。
python3 -B -m simulation_validation freeze \
  --production-audit "$validation_root/source_audit/local_before.json" \
  --output "$source_manifest"
python3 -B -m simulation_validation plan \
  --catalog "$validation_root/cases_r3.json" \
  --source-manifest "$source_manifest" \
  --output "$validation_root/batch_new" --jobs 8

# 显式离线运行：最多 8 个普通测试进程，不创建 AI 子代理
python3 -B -m simulation_validation run \
  --catalog "$validation_root/cases_r3.json" \
  --source-manifest "$source_manifest" \
  --output "$validation_root/batch_new" --jobs 8
```

清单 `cases_r3.json` 是 11 次独立、已封口且有失败证据的实际记录，使用原 manifest 的 bag SHA256。`catalog` 与 `freeze` 没有 `--output` 时不写文件；需要新清单时显式指定 SSD 上不存在的文件路径。源码改变后旧 manifest 会拒绝运行，应重新冻结并单独登记来源，不修改原清单来冒充同版复现。

## 验证内容与范围

|入口|真实调用|证据范围|
|---|---|---|
|`replay.py`|`ModeAwareGraspTaskNode` 原构造、reset、订阅回调；原 `generate_tabletop_proposals` 与配置解析器|真实历史消息和几何输入的组件回放；任务 start/执行服务没有调用|
|`transport.py`|仅替代进程内 ROS 传输、参数读取及时钟；使用原 TF 缓冲实现|传输替身，不是物理模拟；不构造 MoveIt、执行器或预测成功回复|
|`rgbd_fault.py`|原 RGB-D 融合和 `estimate_object_geometry`|真实 RGB-D 窗口及派生的背景深度缺测；不是渲染相机|
|`bootstrap_replay.py`|原 `bounded_observation_prefix`|真实 MoveIt 40 点轨迹和 10 条控制参考记录的失败重现；不执行规划、重定时或轨迹|
|`observation_replay.py`|原 `generate_reachable_observation_views`、URDF FK 与终点检查|真实冻结搜索输入；首次真实 5 秒 CPU 预算，再按本次实测时钟精确复放；不是历史单调时钟或完整 MoveIt 决策|
|`action_transcript.py`|原序列化 MoveGroup 请求和结果的精确配对|录制传输；不运行 MoveIt 求解器，未录制请求/服务直接拒绝|
|`failure_guards.py`|原事务配置门控、原版本及当前版本 contact codec|重现真实配置失败与六份原生产者重建的编码输入；缺失候选和未执行几何链明确保留|
|`boundary_probe.py`|原生 socket 系统调用拒绝、私有 namespace、设备与只读挂载检查|验证运行边界，不等同于抓取算法通过|

每份记录保留原 ROS 消息类型、MD5、定义、序列化 payload、header 纳秒和 bag 接收纳秒。故障调度另存 `delivery_ns`，不改写历史时间；通信故障使用固定种子 `20261104`，注入至少 5 秒且超过原记录中对象有效期 1 秒的延迟，以及 0–200 ms 抖动。生产有效期本身保持原值。

每个子目录包含 `case_input.json`、`events.jsonl.gz`、`message_definitions.json`、`historical_first_failure.json`、两次几何/任务回调/延迟输出，以及实际 stdout、资源统计、导入审计和隔离结果。`case_result.json` 中的 `replay_acceptance_passed` 仅代表这些明确列出的检查通过。历史失败、完整任务成功和物理抓取成功是不同字段。

首次终止失败取本轮第一条 `FAILED`，不取后续 slot-release，也排除上一轮缓存消息。启动前失败若无 `FAILED` 消息，则引用原 runner 失败记录并保留缺失接收时戳为 null；各轮原始候选拒绝与补视审计另列，不能将第一次候选拒绝误当作完整任务终止原因。

## 原始 RGB-D 缺测实验

```bash
python3 -B -s simulation_validation/isolation.py run \
  --output "$validation_root/rgbd_fault_new" \
  --source-manifest "$source_manifest" \
  --cpus 4 --timeout-sec 180 -- \
  -m simulation_validation.rgbd_fault \
  --catalog "$validation_root/cases_r3.json" --case case_11
```

本例必须恢复录制中的运行内参：原生流 640×480，经既有几何校正后画布为 653×489。使用包围所选三帧窗口且几何激活时戳在窗口之前的相机参数记录，逐项核对内参稳定性；不缩放图像、不重写深度单位。参数快照不等于逐曝光 SDK 绑定，报告保留该限制。

旧 `tools/replay_grasp_registration_bag.py` 漏传生产调用已经使用的 `support_minimum_span_m`。独立适配器读取并执行生产调用中的原表达式，恢复当前夹爪的支撑范围；不改旧工具或生产算法。旧参数接线失败的 r1/r2 结果保留，不能当作线上算法失败或隐去。

## bootstrap 失败重现

```bash
python3 -B -s simulation_validation/isolation.py run \
  --output "$validation_root/bootstrap_new" \
  --source-manifest "$source_manifest" \
  --cpus 4 --timeout-sec 120 -- \
  -m simulation_validation.bootstrap_replay \
  --receipt '/home/zhuyupei/ssd_data/实验记录/Robot-Controller/maintenance/r27_observation_planning_20261102/planar_target_attempt_20261104_r4/bootstrap_prefix_cause_review_r1/replay_receipt.json'
```

原函数应再次拒绝 `observation prefix has insufficient directional command delta`。此处“通过”指成功复现原失败，未修改控制参考、阈值或原轨迹。

## 补视数值搜索与动作传输回放

```bash
observation_source='/home/zhuyupei/ssd_data/实验记录/Robot-Controller/maintenance/r27_observation_planning_20261102/attempt2_observation_failure/fk_search_replay_source_r2/source.json'
python3 -B -s simulation_validation/isolation.py run \
  --output "$validation_root/observation_capture_new" \
  --source-manifest "$source_manifest" --cpus 4 --timeout-sec 120 -- \
  -m simulation_validation.observation_replay \
  --catalog "$validation_root/cases_r3.json" --case case_05 \
  --source "$observation_source"

# 新输出目录、相同源码清单及输入；重放刚刚实测的时钟，不伪造历史时钟。
python3 -B -s simulation_validation/isolation.py run \
  --output "$validation_root/observation_repeat_new" \
  --source-manifest "$source_manifest" --cpus 4 --timeout-sec 120 -- \
  -m simulation_validation.observation_replay \
  --catalog "$validation_root/cases_r3.json" --case case_05 \
  --source "$observation_source" \
  --replay-clock "$validation_root/observation_capture_new/clock_transcript.json"

python3 -B -m simulation_validation run --check action-transcript \
  --catalog "$validation_root/cases_r3.json" --source-manifest "$source_manifest" \
  --recorded-batch "$validation_root/batch_r1" \
  --output "$validation_root/action_transcripts_new" --jobs 8
```

首次真实预算运行仍受主机负载影响，不保证每次新捕获的搜索分支一致。时钟回放要求逐调用位置、调用次数、输入及源码版本相同，再比较未经舍入的完整输出；它只证明本次离线搜索可复现。观察候选仍需完整路径、真实到达测量及后续门控。

`action_transcripts_r1` 已匹配 1,047 对原 GoalID；10/11 组通过，case_04 两对原 bag 接收时刻倒序，原数值分别为 -0.003634691 秒与 -0.000170947 秒。负值不改写成零，不通过排序掩盖。`recorded_roundtrip_sec` 是该版本报告中的原 bag 接收时差字段，不是实测网络往返延迟。源码 guard 未放宽；该批次退出码 1 和未通过结果均保留。

其他独立失败点的真实调用命令在 `transaction_guard_r1/command.json`、`contact_codec_replay_r1/command.json` 中。`decision_review.py` 默认只读汇总；完整阶段一尚未完成时退出码为 1，不能将“报告已生成”误读为验收通过。

## 尚未覆盖的验收

- 全部 11 轮首次失败产生环节的完整重执行尚未完成。历史状态归因、真实组件回放、独立 bootstrap 失败重现分别报告，不合并称为端到端复现。
- 没有运行本轮 MuJoCo `mj_step`、完整机器人动态模型或完整任务状态机执行；没有规划/夹持/抬升成功声明。阶段二需闭合虚拟关节反馈、原任务流程、独立 MoveIt 和 MuJoCo。
- 阶段三的随机场景批量物理实验尚未开始；当前 11 组是真实历史记录，不是随机生成场景。延迟随机种子不代表已完成随机场景实验。
- URDF/MJCF、50 mm 夹爪、TCP、手眼和时间源的差异见本次 capability audit。尚未证明模型全域等价、执行器响应或相机曝光时钟准确度。
- 首次失败的历史归因不等于本轮重算了原 MoveIt 场景；普通几何回放不恢复可选 fused surface/inferred box，仍保留原安全检查。

计算和显示分工见 [RESOURCE_ALLOCATION.md](RESOURCE_ALLOCATION.md)：YOLO 暂缓，阶段一 CPU，后续复用现有 WSL GPU 推理、Windows 原生 4070 只读查看器。没有自动向实机部署的入口，本轮没有连接远端推理或修改 GPU/VMware/网络配置。

## 用户后续选择：Windows 原生显示

用户随后要求先看到 Windows MuJoCo 画面，并选择原生窗口及独立 Python 环境。已新增单独的显示入口，详细安装步骤、当前下载地址与实际验证边界见 [WINDOWS_VIEWER.md](WINDOWS_VIEWER.md)。这不改写上述阶段一验收记录，也不代表完整抓取任务已通过。

## 后续：有边界的自动实验

已按用户后续要求增加固定轮数的“实际原后端物理执行→完成/超时→读取原结果→保存摘要”入口、稳定会话包与原子发布。真实基线、计时定义、明确保留的物理失败、契约/实际物理/完整任务验证界限及启动停止命令见 [AUTOMATED_EXPERIMENTS.md](AUTOMATED_EXPERIMENTS.md)。这些新增真实 mj_step 运行不回写此前阶段一的历史验收结论。

## 后续：规则物体仍对算法未知

新场景的真值仅供世界生成器和评估使用。独立传感器包边界、生产部署排除、有限预检命令与当前相机/CAD 遮挡未通过项见 [UNKNOWN_OBJECT_VALIDATION.md](UNKNOWN_OBJECT_VALIDATION.md)。当前没有完整未知物体抓取成功，也没有将被拒绝的虚拟 RGB-D 传给算法。
