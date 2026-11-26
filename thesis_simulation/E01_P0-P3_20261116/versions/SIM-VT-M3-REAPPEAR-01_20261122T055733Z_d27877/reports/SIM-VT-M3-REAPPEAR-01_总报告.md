# SIM-VT-M3-REAPPEAR-01 中文总报告

正式派发 1 次，发生积分的正式试次 1 次，原积分 47451 步、参考写入 47451 次，正式曝光 1424 次。终止状态 POST_STOP_OBSERVATION_TARGET_REACHED。

## 独立初始化与冻结路径

重新建立同一 carton 名义初态和机器人状态，独立沉降 128 步。新增独立初始化 1，新增物体实例 0。通过 46701 个原生 2 ms 离散参考边界检查。
同进程零积分预检 SAME_PROCESS_ZERO_STEP_PREFLIGHT_PASS，独立正式首帧 PASS。原物理守卫和冻结 M3、YOLO、Tracker、Q1/Q2、抽象触觉与 R0 保持原参数。
相对上轮初始腕部光心位移 4.345 mm，旋转 1.000°。
隔离进程返回码 0，隔离守卫回执通过 True。

## 完全出画与实际在线输出

冻结观察段取得 82 次部分出画曝光，110 次完全出画曝光。全试次同口径完全出画 110 次。最长一段有 110 次不同曝光，曝光首末跨度 7.266 s。
使用封存实际机器人和目标的 2 ms 状态复算，最大完全出画首末跨度 7.382 s，区间 10.738 至 18.120 s。
完全出画时实际发布任一路可用掩码 0 次。冻结门计数 {'v1': {'q1': {'REJECTED': 110}, 'q2': {'REJECTED': 110}}, 'v2': {'q1': {'REJECTED': 110}, 'q2': {'REJECTED': 110}}}，最末合法锚点的最大年龄 9.600 s。
完全出画要求覆盖盒体和印刷顶面的完整投影包络与画幅的几何交集为空，并且独立无遮拦栅格为零。遮挡、漏检、无效深度、门控和出画使用不同证据。

## 重新入画与恢复

首次回入 第 269 帧、源步 9095、仿真 18.190 s。回入后首次实际 YOLO 调度 第 270 帧、源步 9128、仿真 18.256 s，首次合法新锚点 第 303 帧、源步 10228、仿真 20.456 s。完整回入观察窗的准入新锚点 第 411 帧、源步 13828、仿真 27.656 s。
两路锚点透传、Tracker 重建和 M3 外观参考换锚核对为 True。首次新锚点关联的首个同锚合格 M3 为 第 304 帧、源步 10262、仿真 20.524 s，仿真间隔 0.068 s、实际消费完成间隔 329.283 ms。
准入新锚点后的观察窗有 8 次当前可用 M3 更新，两路独立 IoU 达到 0.50 的更新 8 次，首个为 第 412 帧、源步 13862、仿真 27.724 s。新增正确像素 {'v1': 364, 'v2': 364}，新增误覆盖 {'v1': 0, 'v2': 0}。
接近前回执为 PASS，原因列表 []。
第 268 帧在 18.124 s 先出现几何交集，无遮拦栅格像素为 0。首个实际像素支持回入另记为 第 269 帧、源步 9095、仿真 18.190 s。
独立读取封存支持栅格 {'fully_out': 220, 'post_first_anchor': 2, 'post_guard_anchor': 16}。完全出画阶段两方法累加实际恢复像素 0。实际 M3 扩展逐像素对照基础掩码与几何、外观支持的交集。

## 抽象触觉与视触觉共观测

抽象触觉实际交付 9490 个，其中有效非零 87 个。指侧实际边界计数 {'right_only': 435}。

| 方法 | 候选曝光 | 合格曝光／触觉样本 | 首末跨度 s | 连续 s | 接触 M0／M3 IoU 中位 |
|---|---:|---:|---:|---:|---:|
| V1 | 0 | 0／0 | 未观测 | 0.000 | 0.4708／0.4823 |
| V2 | 0 | 0／0 | 未观测 | 0.000 | 0.4708／0.4823 |
首次许可指垫接触为 94.290 s。
首次有效非零抽象触觉为 94.296 s。
停闭请求为 94.306 s。
实际停止反馈为 94.658 s。
实际停止后观察 0.500 s。墙钟和锁步仿真时钟分开保存，详见时延报告。

### 接触期零候选的回执
V1 专项核对覆盖 13 个接触曝光。检测结果 {'not_scheduled': 9, 'no_detection': 4}，实际 Q1 为 {'VALID': 13}，Q2 为 {'UNKNOWN': 13}，原因 {'NO_REGIONAL_MAJORITY_EVIDENCE': 13}。两路接触曝光实际可用掩码数合计 0。
接触前最后一个两路均可用的曝光为第 1378 帧，仿真 92.124 s。首次非零触觉时该帧龄 2.172 s，视觉时效门限 0.200 s。
接触时仍有当前 RGB-D 与内部掩码候选。可用性判定和独立掩码评分均记录了该阶段证据缺口。

## 分项验收

| 项 | 状态 |
|---|---|
| NEW_INITIALIZATION | PASS |
| NEW_CAMERA_CONDITION | PASS |
| NATIVE_PLANNING | PASS |
| PARTIAL_OUT_OF_FRAME | PASS |
| FULLY_OUT_OF_FRAME | PASS |
| VISUAL_UNAVAILABLE_HANDLING | PASS |
| REAPPEARANCE | PASS |
| NEW_YOLO_ANCHOR | PASS |
| TRACKER_REINITIALIZATION | PASS |
| M3_RECOVERY_AFTER_REAPPEARANCE | PASS |
| Q1_Q2_BEHAVIOR | OBSERVED |
| ONLINE_DELIVERY | PASS |
| TACTILE_DELIVERY | PASS |
| QUALIFIED_COOBSERVATION | NO_QUALIFIED_COOBSERVATION |
| STOPPING_FEEDBACK | PASS |
| LATENCY | MEASURED |
| ARTIFACT_REPRODUCIBILITY | PASS |

证据范围为同一 carton、新独立初始化和一条观察轨迹。本轮已封存并停止，正式 M0–M6 保持 HOLD。
