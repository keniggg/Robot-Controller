# SIM-VT-MOTION-01 Windows 手动交接

解压到较短的本地路径。先读 reports/SIM-VT-MOTION-01_总报告.md。包内文件清单.csv 列出成员长度和 SHA-256，小包还有来源对应表.csv。

在解压目录运行对应包的标准库重算。

    py -3 -I -B source\verify_motion_release.py --root . --mode full
    py -3 -I -B source\verify_motion_release.py --root . --mode chat

两包可重算 TP/FP/FN 对应的 IoU、固定 964/49 分母转移、Q1/Q2 放行以及接触期有效交付交集。完整包保存所有新增掩码、点池与逐点筛选证据、四组图和完整执行源码。小包保留逐帧评分及重点图。

完整 RGB-D 因果回放、监督评估及叠加图复建依赖父版本。保持各父版本原名，按 configs/motion_parent_dependencies.json 的相对目录和 SHA-256 准备 MASK-PROP、CONTACT、QUALITY-TRAJ、TRACK 与 QUALITY 历史索引。原始封存图像、深度和独立监督的具体文件引用位于输入与评价配置。
