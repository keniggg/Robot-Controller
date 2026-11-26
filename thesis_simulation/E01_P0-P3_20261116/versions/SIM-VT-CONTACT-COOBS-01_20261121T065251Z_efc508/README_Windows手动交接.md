# SIM-VT-CONTACT-COOBS-01 Windows 手动交接

完整包包含本轮实际原始数据、规划、监督、分析、研究代码与论文图。建议解压至简短路径，例如 `C:\vtcc01`，以解压根作为当前目录运行：

```powershell
py -3 -B source\audit_contact_release.py --root . --mode full
py -3 -B source\audit_contact_native_admission.py --root .
```

若存在触觉摘要，可另使用只读的触觉与停闭事件对账：

```powershell
py -3 -B source\audit_tactile_stop_archive.py --tactile raw\contact_attempt_001\tactile --decisions raw\contact_attempt_001\decisions
```

CHAT_REVIEW 小包适合直接上传审阅。先读中文核查摘要和原验收报告。另有原样逐帧与区段表、真时钟关键原始日志片段、精简图和来源对应表。对小包单独解压后运行：

```powershell
py -3 -B source\audit_contact_release.py --root . --mode chat
```

只读复算使用本包已有数据。冻结工况对应单一 carton 代理，在线触觉为 abstract tactile。正式 M0–M6 为 HOLD。完整包与小包的独立解压报告在原 SSD 的 `handoff`，每个包内附 UTF-8 BOM 文件清单。
