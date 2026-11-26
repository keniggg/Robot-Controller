# P3-R 部署视觉接口与可用性审计

本目录是新隔离研究适配，不回写生产代码，不启动ROS、相机或机械臂，不训练模型。

## 实际存在的组件

- 冻结源码 `source_snapshot/active_worktree/.../vision/yolov8_detector.py` 可独立按文件载入，只有NumPy顶层依赖，真实预测时调用Ultralytics。复用其target=carton、conf0.50、IoU0.45、imgsz640、CPU、require_instance_mask规则，不修改生产实现。
- 分割权重 `carton_segment_model/best.pt` SHA256 `8aa5ff5112ac9912471323feaba61d3ecc955b91959233d57ba6c41857853ef6`，实际task=segment、names={0:carton}。
- 本机torch2.4.1+cpu、Ultralytics8.4.80、OpenCV4.13.0均已安装，无需联网安装。checkpoint声明8.4.82不是当前库版本；兼容性按实际加载/推理判断。
- 一张旧合成RGB实际CPU推理已完成：加载0.191s，首次推理1.489s，0box/0mask。见availability.json；它只证明可执行与该图无检出，不证明合成原语属于训练carton，也不是部署精度验收。未做稳态/批推理benchmark，不能用首次延迟代表稳态。
- 现有 `PoseEstimator` 负责坐标变换，依赖ROS TF/配置姿态；不能据此声称具有独立完整物体6D位姿估计。`TargetObservation` 是带关联身份的测量边界，不是已验收的图像跟踪器。

## 新观察接口

`VisualObserver.observe(RGB uint8, depth float m, intrinsics, frame_id, acquisition_sim, delivery_sim, depth_support_mask, prediction_scheduled)` 没有任何GT掩码、物体尺寸、真值位姿或接触输入。每5个regular采集帧调用一次真实YOLO；事件帧不额外改变固定预测预算。其它帧标not_scheduled，因果coast不返回fresh mask，不把旧mask当新预测。

真实预测为空时保留no_detection/lost/null pose；不以GT补mask、位姿或身份。连续失视是由真实调度时刻的检测状态因果外推，失视边界受约3Hz预测节拍限制，不是15Hz全部帧都独立执行了YOLO。

位置/PCA只使用预测mask内有效深度。输出是可见表面质心和PCA轴代理，保留符号、对称及遮挡歧义；不是完整物体坐标原点/方向，`full_object_pose_estimated=false`、物体四元数null。没有预测或足够深度时代理也为null。完整对象姿态误差指标仍不具备可辨识依据。

GT仅在预测序列写完`prediction_metrics.json`后，由独立`offline_mask_comparison`读取，用于IoU/precision/recall和理想可见性评价。未调度的帧不生成fresh IoU。预测空掩码在有目标可见真值的已调度帧可记IoU/recall0，不能记成预测器不可运行；推理异常则指标null。

## 实际运行与文件

由主代理把visual_observer.py、run_visual_validation.py复制至新版本project/perception，test_visual_observer.py复制到project/tests。

1. `--historical-probe`只选一张既有真实A采集的RGB/校正未滤波深度，加载对应历史支持mask，保存至results/vision_history_probe。无完整语义GT，不能算分割accuracy，更不是新动态试次。
2. `--dynamic --predict-every 5`只读取新动态manifest及raw/observations.jsonl，预测后才打开GT/frames.jsonl。输出results/vision/<trial>/prediction_metrics.json与metrics.json、predicted_masks/*.npy和results/vision/manifest.json。
3. manifest记录原RGB/depth/support/GT/模型与脚本SHA、trial映射、真实YOLO调用次数/耗时、新鲜mask数、no_detection数及lost时长。所有新数据在新版本SSD目录；已存在结果目录会拒绝覆盖。

缓存目录必须先mkdir，设置YOLO_CONFIG_DIR/XDG_CACHE_HOME/MPLCONFIGDIR/TORCH_HOME到新版本logs/vision_runtime后再import Ultralytics。最初单图软件探测的配置父目录未先建立，库曾回退/tmp/Ultralytics；该事件只涉及临时配置，未写原控制仓库，实际版本runner已显式mkdir修正。

## 验证边界

12项纯软件观察契约测试已通过，覆盖GT隔离、空预测、无fresh复用、时钟/帧龄、支持域、位姿代理、软件跟踪状态和离线掩码评价。这些是接口测试，不是分割性能、完整目标6D姿态或新抓取通过。动态实际检出结果必须由主代理运行后另行报告。
