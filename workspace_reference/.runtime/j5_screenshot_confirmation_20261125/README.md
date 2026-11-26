# 截图后的原流程确认与短时对照基线

截图底部的原文是「已按新鲜实测角同步滑条；没有发送运动，请重新操作目标关节」。现有 GUI 在这一分支刷新显示并清空旧的滑条待发输入。与截图路径相关的四项原有离线测试通过。现场再操作滑条后，收到新控制周期的实测运动响应，驱动报告 `CONFIRMED:MEASURED_DIRECTIONAL_RESPONSE`、`motion_enabled=true`。 [GUI 原始状态分支](/home/zhuyupei/alicia_wa_full/.worktrees/protocol-v3-upgrade/src/alicia_flexible_grasp_supervisor/gui/widgets/joint_control_widget.py:963) · [离线日志](gui_offline_tests.log)

当前 J2 从约 −0.79° 到约 +19.95°，J5 约 −1.05°。空闲手动状态下，3 秒内观测到 25 次成功位置写入，六轴目标字均相同。30 条实测编码器反馈与原始串口回包逐条匹配，全部六轴的峰峰值为 0。J2 当前下发目标与编码器实测相差 9 个计数，约 0.791°。这个窗口只验证了现有重复保持。替换成实测角作为新目标会改变对照变量，后续对照需要使用相同的保持目标。 [原始样本和汇总](REPEATED_HOLD_BASELINE.json)

当前 ROS 驱动只在启动加载保持帧频率，没有在线进入短时单次持位的入口。继续发送重复帧会使单次持位对照失效。另开 SDK 进程会与当前持有者竞争，并且关停或重开串口可能改变本轮已确认的状态。此轮只做了现有重复保持的基线，未发送单次持位或开始抓取。 [驱动参数读取](/home/zhuyupei/alicia_wa_full/.worktrees/protocol-v3-upgrade/src/real-arm/alicia_d_driver/src/alicia_d_driver_node.cpp:283) · [重复写入路径](/home/zhuyupei/alicia_wa_full/.worktrees/protocol-v3-upgrade/src/real-arm/alicia_d_driver/src/alicia_d_driver_node.cpp:2367)
