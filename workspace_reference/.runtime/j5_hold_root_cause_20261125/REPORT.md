# J5 持位摆动的根因排查

## 已复核的证据

10°/s 设备速度下，自动任务已空闲，GUI 在手动模式。新记录的 28 条 J5 目标保持在 `1217`（−73.04°），33 条被接纳的编码器与原始串口回包逐条一致，实测摆幅 0.967° 峰峰值。在驱动日志覆盖的 86.0 秒内，受节流的多条反馈分别记录到 J5 为 −73.7° 和 −72.6°。首条出现偏离的反馈早于本段首条反馈过期告警约 73.6 秒。最后反馈中断和暂停发送发生得更晚。

两次旧故障到了约 −86.0° 的 J5 目标后仍摆动，故障时连续的位置写与编码器回包节拍接近 120 ms 和 100 ms。相同写入节拍也曾在其他姿态保持静止约 39.72 秒和 24.48 秒。降速后的整轮曾在 J5 同一目标通过停稳，但其余轴终点最多相差 28.21°。这些证据支持固定目标下的持位问题，无法把因果分给重发节拍、伺服位置环或当前姿态的机械负载。

记录还包括反馈跳变过滤与后续超时。主机的串口解析发生在设备采样之后，解析间隔不能直接当成设备采样间隔。这些事件需要单独核对，不能拿反馈过滤或恢复后的平坦数据替代摆动窗口。

- [本轮原始样本](</home/zhuyupei/ssd_data/实验记录/Robot-Controller/maintenance/j5_manual_hold_recurrence_20261125t082000z/passive_sample.json>)
- [首条固定目标附近的驱动原日志](</home/zhuyupei/ssd_data/实验记录/Robot-Controller/maintenance/j5_sdk_speed_live_20261125/console.log:2441>)
- [较早反馈过期警告](</home/zhuyupei/ssd_data/实验记录/Robot-Controller/maintenance/j5_sdk_speed_live_20261125/console.log:2572>)
- [时序和跨轮次对照复算](COMPARE.json)

## 能区分根因的台架对照

官方 Alicia-D SDK v6.1.0 的点位调用发送一次目标。等待循环只查位置，第一次进入容差即可结束。公开协议说明位置查询和位置写分属不同接口。厂家需要先确认当前设备和固件允许的单次持位时长、看门狗行为以及台架的停止方式。官方 SDK 的到位返回只供记录，停稳由独立编码器窗口和视频判断。 [SDK 位置调用](https://github.com/Synria-Robotics/Alicia-D-SDK/blob/v6.1.0/alicia_d_sdk/api/synria_robot_api.py#L239-L263) · [SDK 等待循环](https://github.com/Synria-Robotics/Alicia-D-SDK/blob/v6.1.0/alicia_d_sdk/api/synria_robot_api.py#L830-L862) · [Alicia-D 公开协议](https://docs.sparklingrobo.com/docs/alicia-d-series/protocol/doc_00_intro)

使用厂家确认适用的台架和现场监护，固定同一台设备、同一固件、同一整臂姿态与夹爪载荷、同一位置与速度请求、同一观测时长及反馈节拍。每轮只允许一个串口所有者。记录原始发送、编码器的纳秒时间戳和同步视频。视频用于检查约 8 Hz 的历史摆动，编码器按原连续 0.8 秒、峰峰值不超过 0.0025 rad 的规则复算。保留所有失败和反馈中断窗口。较长间隔、回复缺失或时钟来源变化时，标为证据不足。

| 对照 | 唯一计划区别 | 归因条件 |
|---|---|---|
| A | 现有重复位置保持帧 | 先确认能在台架条件下复现，取得六轴原始位置和真实帧节拍 |
| B | 厂家支持的单次位置命令后由位置查询观测 | A 与 B 都有完整持位和反馈证据，摆动在 B 消失后还需反向复现。若更换了主机、串口传输实现或其他条件，结论限于两种组合之间存在差异 |

若 A 和 B 都能复现同类摆动，优先由厂家分别核对伺服位置响应和传动间隙、安装刚度及姿态负载。若只有重复位置写在同一传输条件下稳定触发，优先查固件对重复位置帧的处理，再设计保留真实写入凭据的驱动修正。若 A 无法复现或任一侧失去反馈，本轮无法归因。任何真机对照需现场另行执行，当前材料没有能够向设备发送数据的执行脚本。

## 保持帧和已知限制

现有驱动在成功写入后才发布 SDK 位置证据。物理参考逻辑要求正常写入和编码器证据各至少三条、覆盖 0.3 秒、最新不超过 0.5 秒，相邻证据间隔不超过 250 ms。停掉写帧或把查询当成写入都会改变原语义。现阶段保留发送节拍、速度和原保护，先区分摆动来源。 [保持帧发送](/home/zhuyupei/alicia_wa_full/.worktrees/protocol-v3-upgrade/src/real-arm/alicia_d_driver/src/alicia_d_driver_node.cpp:2367) · [物理参考契约](/home/zhuyupei/alicia_wa_full/.worktrees/protocol-v3-upgrade/src/real-arm/alicia_d_driver/include/alicia_d_driver/physical_reference_contract.hpp:118) · [采样连续性](/home/zhuyupei/alicia_wa_full/.worktrees/protocol-v3-upgrade/src/real-arm/alicia_d_driver/include/alicia_d_driver/physical_reference_ros.hpp:194)
