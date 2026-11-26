# SIM-VT-MASK-PROP-01 Windows 手动交接

解压到较短的本地路径。从 reports/SIM-VT-MASK-PROP-01_总报告.md 开始阅读。包内文件清单.csv 列出每个成员的长度和 SHA-256，小包另有来源对应表.csv 与完整包逐项对应。

在包目录用标准库核对，按包类型选择 mode full 或 mode chat。

    py -3 -I -B source\verify_mask_prop_release.py --root . --mode full
    py -3 -I -B source\verify_mask_prop_release.py --root . --mode chat

两包均能复算掩码分数和 Q1/Q2 统计。完整包保存所有新增掩码及完整科研图，小包保存全部评分表和两组关键图。两包按相对目录和 SHA-256 引用原 RGB-D 及监督。重新运行实际跟踪、重算真值栅格评分或重建叠加图时，把父版本按原名放在同一 versions 根下。父 ZIP 名称和摘要见 configs/parent_data_dependencies.json，监督祖先见 configs/evaluation_protocol.json，完整命令见复现说明.md。
