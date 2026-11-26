# 离线RGB-D记录适配器（未部署）

本目录独立于生产入口，仅准备/验证记录字段。实验结果见[准备报告](/media/zhuyupei/SanStand/实验记录/Robot-Controller/maintenance/rgbd_recorder_prep_20261027T030256Z/PREPARATION_REPORT.md)。

- [实现前字段](FIELDS_BEFORE.md) / [实现后字段](FIELDS_AFTER.md)
- [六平面/模型/同读证据绑定](frames.py) / [冻结的原采集器工具](frozen_helpers.py)
- [计数、排他写入和封口](recorder.py) / [接受与拒绝事件日志边界](producer_events.py)
- [owner与高级参数字段输入](evidence.py) / [有界同戳组帧](transport.py)
- [明确标注的模拟夹具](fixtures.py) / [8文件离线回归](tests/)
- [待确认采集预算](capture_plan.json) / [未来单次命令，仅计划](FUTURE_SINGLE_CAPTURE.md)
- [未完成项](UNFINISHED.md) / [源码SHA清单](SOURCE_SHA256SUMS)

复用的旧采集器未修改；原生、对齐未滤波、未滤波校正与实际处理后输入分开。缺owner/epoch/高级参数或源端总计数时保留unknown，绝不反推或填零。30预热+150分析仍待确认。未来live_once.py入口未运行，其生产侧证据及伴随流仍待接线/实际验收；当前不能据离线通过认定现场协议已完成。

离线复查只使用run_offline_suite.py或check_existing_samples.py，输出新名称且日志直接SanStand。worker内禁止ROS/SDK/模型导入、网络及子进程，文件写入仅限独立外盘worker目录。保存的历史源码/参考入口不执行。模拟不是实物数据、滤波回放或精度验收。
