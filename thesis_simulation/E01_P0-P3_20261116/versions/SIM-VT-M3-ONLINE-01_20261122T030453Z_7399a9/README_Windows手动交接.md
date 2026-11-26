# SIM-VT-M3-ONLINE-01 Windows 手动交接

建议解压到较短的本地路径。先阅读 reports/SIM-VT-M3-ONLINE-01_总报告.md。包内文件清单.csv 给出成员长度和 SHA-256，小包的来源对应表.csv 对应完整包。

在解压目录选择对应模式运行标准库只读复算。

    py -3 -I -B source\verify_m3_online_release.py --root . --mode full
    py -3 -I -B source\verify_m3_online_release.py --root . --mode chat

验收包括在线时钟、掩码 IoU、合法触觉样本和连续共观测区段。完整包保存本轮实际记录和科研图。小包含评分表、证据摘要、关键图和实际接线源码。源父模型及运行依赖见 audit/frozen_parent_ledger.json，正式运行的实际命令保存在独立守卫回执中。
