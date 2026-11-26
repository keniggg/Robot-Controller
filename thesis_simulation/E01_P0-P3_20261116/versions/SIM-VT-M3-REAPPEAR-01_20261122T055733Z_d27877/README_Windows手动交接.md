# SIM-VT-M3-REAPPEAR-01 Windows 手动交接

解压到较短的本地路径。先阅读 reports/SIM-VT-M3-REAPPEAR-01_总报告.md。包内文件清单.csv 给出成员长度和 SHA-256。小包的来源对应表.csv 将副本绑定到完整包。完整包包含本轮正式归档，历史的全量 RGB-D 通过父版本及哈希引用。

在对应解压目录运行标准库只读复算。

    py -3 -I -B source\verify_m3_online_release.py --root . --mode full
    py -3 -I -B source\verify_m3_online_release.py --root . --mode chat

一次性 Linux 仿真许可仅用于来源审计。正式 M0–M6 保持 HOLD。
