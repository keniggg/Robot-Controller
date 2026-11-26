# Windows 手动交接

从本包的 reports/SIM-VT-DETECTOR-DIAG-01_总报告.md 开始阅读。六张表分别保存原始曝光身份、解码候选、逐阶段筛选、监督匹配、M3/Q2 像素核对及视觉参考时序。latency_audit.csv 保存父试次和本次不同来源的实测墙钟。

完整包包含 151,200 行解码候选及按曝光分组的系数数组。小包包含逐帧筛选与监督统计、报告和关键图。原始 RGB-D 和权重由父版本文件路径及 SHA-256 引用。所有原图索引来自同一条已封存 MuJoCo 试次。

任一包解压后，使用 Python 3 标准库在本地复算候选数、接触期票数及年龄时序。
```powershell
py -3 source_snapshot/verify_diagnostic.py
```
两包各自内嵌 文件清单.csv，并在 SSD/handoff 目录提供外部清单、包 SHA-256 及独立解压回执。源码入口中 input_custody.py 核对上游文件，detector_diagnostic.py 采集冻结输出，visibility_score.py 和 q2_score.py 负责事后独立评价。Linux 原路径与原环境用于完整重建。查阅和执行上述数值复算无需启动模型。
