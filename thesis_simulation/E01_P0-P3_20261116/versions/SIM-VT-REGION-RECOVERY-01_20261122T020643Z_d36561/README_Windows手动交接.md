# SIM-VT-REGION-RECOVERY-01 Windows 手动交接

解压到较短的本地路径，先读 reports/SIM-VT-REGION-RECOVERY-01_总报告.md。包内文件清单.csv 列出成员大小和 SHA-256。小包的来源对应表.csv 逐项对应完整包，逐帧精简表的字段投影有单独回执。

在解压目录选择对应模式执行标准库只读核对。

    py -3 -I -B source\verify_region_release.py --root . --mode full
    py -3 -I -B source\verify_region_release.py --root . --mode chat

两包均可重算 IoU、增补像素、来源覆盖、Q1/Q2 门控和接触共观测统计。完整包保存候选、监督来源图、空间误差位图、九条归档回放及五组图的全部新增产物。小包保留逐帧精简数据和关键图。

重跑候选与评价时，应按 raw_references/parent_dependencies.json 保持各父包的目录原名，核验父版本及输入哈希，将各版本放在同一 versions 层级。完整声称的 RGB-D、检测、独立监督及物理状态仍使用原封存父版。
