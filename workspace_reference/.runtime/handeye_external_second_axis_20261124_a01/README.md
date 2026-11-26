# 第二方向冻结候选外部核验

仅离线评价，不拟合、不改正式标定。候选 `e690a00a7daee36efd057818c419e8a749a435687ea0a8c02dd73f876ee762dd` 保持冻结。

本批 s01–s07 实际 completed，共 7 个整站外部观测。s08 已发出 1 条命令，随后因 `SDK source is stale, future or before frozen epoch` 退出，原退出码 1；该失败站不计入完成观测。监督器 END 保留原件及哈希。

| 相对该批真实初始 baseline | 现用 X | 冻结新 X |
|---|---:|---:|
| 板中心 RMS / max (mm) | 1.449004 / 2.600237 | 0.687514 / 0.896785 |
| 板九点法向最大 (mm) | 1.897129 | 0.350981 |
| 板姿态 RMS / max (deg) | 0.298156 / 0.519226 | 0.114584 / 0.174501 |

| 相对冻结训练参考 | 现用 X | 冻结新 X |
|---|---:|---:|
| 板中心 RMS / max (mm) | 2.366140 / 3.381498 | 5.277328 / 5.587210 |
| 板九点法向最大 (mm) | 2.460402 | 2.649310 |
| 板姿态 RMS / max (deg) | 0.722338 / 0.915991 | 0.701667 / 0.747513 |

末站相对该批 baseline 的图像板姿态反推相机转角 11.018211 deg，实测关节经既有 FK 得到 10.980030 deg。图像转轴在初始 camera_link 中为 (-0.840842, 0.122421, -0.527255)。实测关节变化为 J4 +9.228516、J5 +1.582031、J6 +2.109375 deg，J1–J3 无变化。相对更早 02:53 锚点的 29.109609 deg 不冒充本批跨度。

本段新 X 降低了相对本批起点的局部变化，但没有消除相对冻结训练参考约 5 mm 的整体偏移。与前一 J6 外部组中新 X 变差的结果合看，不足以接纳单一新 X，也不能据此证实结构形变。

## baseline 证据与分析修订

初始基线图像 stamp_ns=1795491724066738128，实测关节 stamp_ns=1795491724093792279。归档同 stamp 两份 RGB 全消息字节一致，保留数量和 SHA 后一致性去重，没有近邻替代。

原比较脚本错误要求 `new_batch_baseline` 长保持事件，退出码 1，日志和脚本保留。本批沿 `--previous` 原入口只调用 3 s 稳定记录，本来没有此事件。另存 `compare_batch_baseline_original_window.py`，只将这项分析假设换为原 `accepted_stationary_window` 纯函数对归档消息的复核：duration 0.8 s、min 6、span 0.15 deg、age 0.3 s、gap 0.25 s。now 使用归档 `/charuco/quality` 接收时刻，不使用当前系统时间。返回 9 个样本，六轴峰峰值均为 0，图片在窗口内，q 和末样本 stamp 与 geometry 精确相符。复核 exit 0。该复核不冒充未归档的在线轮询，也不产生动作授权。

7 站 canonical 重算与原始身份核验 exit 0；baseline 补充 exit 0。原初次分析 exit 1 保留。无再拟合，未重算已封存站的 PnP。完整结果见 `FINAL_EXTERNAL_RESULT.json`、逐站 `station_*.json`、`per_station.csv`；复核见 `baseline_stationary_reconstructed.json` 和 `baseline_duplicate_identity.json`。
