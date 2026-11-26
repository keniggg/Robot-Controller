# Windows 手动交接与复算

本包来自唯一物理源 REAPPEAR-01 的配对离线回放。先读 `reports/SIM-VT-CONTACT-VISION-01_总报告.md` 和 `results/验收结论.json`。完整包带有本次生成的掩码和全部逐帧预测。历史 RGB-D 及权重按父版本身份与 SHA-256 引用。CHAT_REVIEW 带有报告、接触专项表、关键图表及核对脚本。

将任一 ZIP 解压至独立目录，在该目录用 Python 3 执行以下命令，可用标准库逐文件核验清单，并从接触期逐帧 TP、FP、FN 重新计算各组中位 IoU。脚本会核对独立曝光分母、门后可用数量、接触共观测摘要和新增调度次数。

```powershell
py -3 source_snapshot/verify_review.py --root .
```

`handoff` 下另有两个包的外部 SHA-256 和解压回执。Ubuntu 生成并验证了交接件。Windows 运行记录由接收端单独留存。
