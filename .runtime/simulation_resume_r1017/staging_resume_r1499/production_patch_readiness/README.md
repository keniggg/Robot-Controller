当前产物是可审阅的普通源码修复补丁，尚未部署到真机源码。完整任务 1510 的最终验收待根代理补入 `FULL_TASK_VALIDATION.json`，当前不据 118 或 61 项检查宣称抓取成功。

修复目标是 `src/alicia_grasp_modes/scripts/unknown_tabletop_perception.py`。未启用图像矫正时，`rectification_rgb_valid_mask` 返回 `None`，表示没有额外的矫正边界遮罩；原调用方把它直接传给要求布尔图像掩码的实测面提取接口，导致输入无效拒绝。候选仅将这个 `None` 转为同图像大小的全真布尔掩码。显式的有效区域数组仍原样传递；原始深度、几何门限、源时效及控制所有权检查保持原样。

标准补丁为 [rgb_valid_none_caller.patch](./rgb_valid_none_caller.patch)，只有 2 行新增、0 行删除。生成后已经将补丁应用到内存中的基准文件并逐字节核对结果，证明不是靠文件名认定同一候选：

- 基准 SHA256：`6f31da113c2c3920ff2955f80e4373d3e906b33aacbf6c008f9e961cdc7d4c1a`
- 补丁应用后完整文件 SHA256：`e24ce1cf27fbcdfeda17131f7ec804007368c91321e67d7be4b08cb089a5c858`
- 补丁 SHA256：`2678cb53fa7716b185dd7ba86f95c2a8e939b771549ff24f989e30e93cbc578c`

实际已完成的验证：

- [118 项调用方检查](/home/zhuyupei/ssd_data/实验记录/Robot-Controller/maintenance/simulation_supplement_completion_20261109T041430Z/rgb_valid_caller_checks_r1497/results.json)全部收集并执行，无失败、错误或跳过，耗时约 65.66 秒。覆盖原调用方的来源、所有权、时效和显式无效掩码拒绝等契约；这是隔离检查。
- [61 项接线检查](/home/zhuyupei/ssd_data/实验记录/Robot-Controller/maintenance/simulation_supplement_completion_20261109T041430Z/perception_candidate_wiring_checks_r1503/results.json)全部收集并执行，无失败、错误或跳过，耗时约 16.02 秒。包含候选默认关闭/开启、实际隔离感知子进程、模块及回调来源、观察器实际来源和源时钟生命周期；这是接线验证。
- [两组实际输入的四项组件对照](/home/zhuyupei/ssd_data/实验记录/Robot-Controller/maintenance/simulation_supplement_completion_20261109T041430Z/arrival_pure_extract_r1492/results.json)保留了原 `None` 拒绝与仅归一化后的实测面返回。它不代替完整 freeze 所有权/时效或跨视角身份回退验收。

需要保持在仿真侧的适配包括：

| 仿真适配 | 为什么不能作为本补丁搬入真机 |
|---|---|
| 由实际 MuJoCo 步进推进的源时钟 | 真机仍需要真实反馈时间和实际超时处理；物理链路通过不等于实时性能通过。 |
| 虚拟 ROS 消息、关节反馈和动作传输 | 真机必须使用真实驱动、真实关节反馈和动作回执。 |
| MuJoCo 模型、接触与夹爪联动求解参数 | 它们描述数值仿真，不是硬件固件或实机控制参数。 |
| 仿真专用速度派生配置 | 当前主运动 scaling 为 0.4、Joint3/4/6 上限为 0.04 rad/s；这些数值来自仿真对照，不包含在本源码补丁中。 |
| 独立双侧受力闭合终点 | 仿真接触力不能代替真实触觉或实机成功判定；本阶段仍未测试抬升。 |
| 候选源码选择器及 Windows 数据桥接 | 用于隔离验证和来源追溯；生产回迁的是普通调用方修复，不是这套仿真入口。 |

既有接触参考修复保存在 [r1382 补丁](/home/zhuyupei/alicia_wa_full/.worktrees/protocol-v3-upgrade/.runtime/simulation_resume_r1017/production_repair_candidate_r1382/production_candidate.patch)，修复点是在几何验证时读取实际已完成的静止控制参考，同时保留原轨迹加速度和反馈约束。该候选已有 [A/B 完整阶段证据](/home/zhuyupei/ssd_data/实验记录/Robot-Controller/maintenance/simulation_supplement_completion_20261109T041430Z/checkpoint_r1421/PROGRESS.json)：两例分别通过当时的 29 项检查，B 仅将物体沿 y 平移 10 mm。它证明这项候选在这些独立补视至闭合流程中被实际验证过，不能扩大为所有场景稳定或真机成功。

本包未执行源码部署、真机连接、额外测试或物理仿真。根代理取得 1510 的真实结束结果后，应新建 `FULL_TASK_VALIDATION.json`，记录验收原文件路径与 SHA256、原 30 项物理结果、实际候选装载、freeze 输入/返回覆盖、诊断完整性及未验证的共同面身份回退。保留当前准备状态记录，不覆盖或重写已有失败结果。
