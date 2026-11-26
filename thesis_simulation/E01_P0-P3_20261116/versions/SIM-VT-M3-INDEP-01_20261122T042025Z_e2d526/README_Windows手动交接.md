# SIM-VT-M3-INDEP-01 Windows 手动交接

解压到较短的本地路径，先阅读 `reports/SIM-VT-M3-INDEP-01_总报告.md`。同一 carton 实例、独立初始化条件、实际守卫结果及停止原因均保存在该报告。两个交接包内的 `文件清单.csv` 给出成员长度和 SHA-256。小包的 `来源对应表.csv` 将各成员逐项绑定到完整包。

在相应解压目录运行标准库只读复算。

    py -3 -I -B source\verify_m3_online_release.py --root . --mode full
    py -3 -I -B source\verify_m3_online_release.py --root . --mode chat

程序在现有逐曝光记录上复算时钟、掩码和共观测，试次未进入的阶段保持未观测。完整包含本轮原始采集或已发生阶段的实际回执，手工审核小包包含报告、关键图、数值表及接线证据。重新执行仿真还需要原 Linux 隔离环境与父版本依赖，既有一次性许可仅作审计。
