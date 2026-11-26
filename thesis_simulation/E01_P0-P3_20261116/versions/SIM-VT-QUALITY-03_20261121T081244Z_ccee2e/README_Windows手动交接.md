# SIM-VT-QUALITY-03 手动交接

先阅读 `reports/SIM-VT-QUALITY-03_验收报告.md`。本轮为封存 RGB-D 的离线因果回放与已有条件回归。完整研究包包含新的源码、协议、逐帧输出、报告和图表。CHAT_REVIEW 包便于独立审阅，保留实际 Tracker/Q1 源码、冻结 Q2、逐曝光评分以及防止数据错配的来源表。

两包均可用标准库复算随包的汇总统计。解压到短路径，在包内运行相应模式。

```powershell
py -3 -B source\verify_q03_release.py --root . --mode chat
py -3 -B source\verify_q03_release.py --root . --mode full
```

原始逐帧回放依赖父版本数据。把本版本与父版本按原版本目录名放在同一 `versions` 根下。清单 `configs/parent_versions.json` 提供位于 `versions` 下的相对路径、父版本 SHA-256 清单身份以及已有父 ZIP 的名称和摘要。

- CONTACT 主输入来自 `Windows_手动交接_SIM-VT-CONTACT-COOBS-01_20261121T065251Z_efc508.zip`，SHA-256 `ad0483708a7840978bd86a5f0c91a1dabdb49a9a89e9ba2f377d5d987a430ff2`。
- N1–N3 与屏蔽分支来自 `Windows_手动交接_SIM-VT-QUALITY-TRAJ-01_20261121T044849Z_8ea49b.zip`，SHA-256 `ec13dfe67bb65dd3a593a0e724a8f69204480add68b08b4931d9e74409f7e808`。
- 历史两条序列使用 TRACK-01、QUALITY-02 与所引用的 E02-B 帧，按输入清单的相对路径和每项内容摘要核对。

本轮两包引用历史 RGB-D 文件。复算图使用封存帧和离线结果。来源表中的原样复用和本轮派生资料分别在各文件的原始报告、脚本与清单中登记。
