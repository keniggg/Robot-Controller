# SIM-E03-B-VT-01 接触期当前视触觉补证

**结果为 BLOCKED，停止于第一关零步进视觉筛查。** 本轮未发现两个相邻接触期曝光均通过冻结预测接收、离线目标匹配和预测域深度诊断。第二关未进入，动态试次 0 次，MuJoCo 新增积分 0 步。接触期在线视觉交付及估计器实际使用仍未验证。正式 M0–M6 保持 HOLD。 [证据台账](../evidence_ledger.csv) · [决策记录](../audit/decision_log.jsonl) · [执行状态](../results/coobservation_status.json)

## 封存基线

核对原验收、正式数据准入、P3 守卫回执和诊断配置。逐条复核了 41 条归档数据流的 28,146 条决策及其取用时钟，与 157 个封存输入的 SHA-256 一致。11 个名义 carton 源组有 295 帧接触期 RGB-D，原计划调度冻结 YOLO 82 次、有效预测 0 次。82 条原结果逐项归档。 [逐条复核回执](../audit/archived_baseline_reverification.json) · [82 条封存漏检索引](../audit/archived_contact_misses_82.csv)

`view_contact_01` 首次接触发生在 9.922 s。该帧仍有 8,058 个可见目标像素，原档未调度推理。10.000 s 原已调度帧仍有 8,057 个可见像素，原结果为漏检。9.930 s 首次交付有效非零抽象触觉，此时最近 RGB-D 帧龄为 8 ms，6.000 s 的最近有效预测帧龄为 3.930 s。这些数值描述原采样和归档取用，冻结 YOLO 在线完成及发布时钟未知。 [基线时钟和档案来源](../audit/archived_baseline_reverification.json)

## 第一关结果

以帧号和原物理时间在推理前固定候选。使用原冻结权重、全尺寸原图 BGR 读取和原实例分割接收配置：carton，置信度 0.50，NMS IoU 0.45，输入尺寸 640，原图尺寸掩码。预测先写入并封口，几何可见性与 GT 掩码仅随后离线读取。预测域深度采用原掩码与支持域交集，比例 0.50。本轮 0.20 s 视觉年龄与 0.040 s 触觉年龄仅为诊断口径。 [预选配置](../configs/screen_contact_frozen.json) · [冻结检测器来源](../audit/frozen_detector_runtime.json) · [预测封口](../audit/predictions_before_offline_supervision.json)

| 数据 | 冻结 YOLO 本轮调用 | 结果 |
| --- | ---: | --- |
| `view_contact_01` 基线对照 95、159、168 | 3 | 正对照 95 复现原预测及原掩码，深度支持 1.000，与可见真值 IoU 0.905。两帧已调度漏检对照均复现 |
| `view_contact_01` 原未调度 156、157、158、160、167、169、170、171 | 8 | 8 帧均漏检。7 帧处于接触，首次右接触帧 157 和首次双侧接触帧 169 分别有 8,058 和 8,041 个目标像素 |
| `right_02` 固定相机静态复算 73、74、75 | 3 | 4.562、4.600、4.668 s，均为连续右侧物理接触的历史状态。三帧均漏检，历史漏检对照 74 一致 |

本轮共 14 次真实离线推理，推理错误 0 次。上述接触样本均有可见目标像素，同时存在不同程度的画幅裁切。失效记录按漏检处理，预测域无掩码时深度比例保留为空。正对照的深度结果印证诊断链路。离线用时单列，在线交付时延未测。 [原接触逐帧表](../datasets/supervision/archived_screen_evaluation.csv) · [静态补筛逐帧表](../datasets/static_screen/supervision/static_screen_evaluation.csv)

静态复算使用另一条既有物理源 `right_02`，恢复同一 carton 代理及其原 Link6 相机配置。三种腕部姿态均由原轨迹实际到达，恢复后通过原碰撞、穿透、限位、开口和物体运动守卫的静态复核。保持封存几何、相机、光照和渲染材质。相机姿态、内参、投影及可见掩码与归档一致。首次复算的逐位图像比对未通过，保存了该输出与日志。对相同三个状态复算并量化差异后，RGB 最大通道差异为 3 DN，深度最大差异约 1.26 µm。预测输入取实际静态复算的原尺寸 RGB。 [静态设置](../configs/gate1_static_candidates.json) · [静态渲染与守卫回执](../datasets/static_screen/static_render_receipt.json) · [首次比对日志](../logs/gate1_static_render_first_exact_attempt.log)

## 守卫和停止记录

第二关标记为 **NOT_ENTERED**。历史回执仍显示 carton 最大轴 78.4 mm 超过临时图元 5–40 mm 范围，原 r27 检查点模型身份与 carton 不匹配。原 r27 参考计划通过结果保留在其自身范围内。未启动新的 carton 计划或动态试次，无在线曝光、触觉和共观测区间可记账。未接通真实硬件，未训练，也未派发研究建议。 [运动准入回执](../audit/carton_motion_admission.json)

## 复核

在新版本根目录运行 `sha256sum --check SHA256SUMS`。预选与原图离线推理脚本见 `scripts/screen_contact.py`，静态复算与冻结预测脚本见 `scripts/gate1_static_replay.py` 和 `scripts/gate1_static_infer.py`。独立复跑静态筛查应先使用空输出目录：

```bash
python3 -B scripts/gate1_static_replay.py --e02b "$E02B" \
  --config configs/gate1_static_candidates.json --output "$EMPTY_STATIC_REPLAY"
python3 -B scripts/gate1_static_infer.py --replay "$EMPTY_STATIC_REPLAY" --coobs-release "$COOBS_RELEASE"
```

`E02B` 指原封存 SIM-E02-B 版本，`COOBS_RELEASE` 指本版在 SSD 上的原路径。动态入口未调用。
