# Windows 手动交接

先阅读 `reports/SIM-VT-APPEARANCE-01_总报告.md`，再查 `results/acceptance.json`、`diagnostics/matrix.csv` 和 `results/p4_tracking/appearance_tracking_per_exposure.csv`。ZIP 内含 UTF-8 BOM 文件清单，可在 Windows 上直接核验和查看论文图。

请解压到较短路径，例如 `C:\vt01`。将解压目录作为当前目录，运行以下标准库只读命令，将结果与 `results/appearance_archive_readback.json` 对比。

```powershell
py -3 -B source\audit_appearance_archive.py --root .
```

跨端接收可复核文件哈希、实验口径和图表。运行曝光来自本轮单次 MuJoCo 先导，属于同源开发试次。后续正式 M0–M6 仍为 HOLD。场景与轨迹来源记录在 `复现说明.md`。
