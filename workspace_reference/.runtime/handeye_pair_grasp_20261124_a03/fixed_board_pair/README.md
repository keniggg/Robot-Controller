# 固定板双站离线复核

在标定板两站之间始终固定的前提下，比较关节反馈预测的相机运动与仅用彩色图估计的相机运动，再与测得的深度板面交叉核对。输入来自两站各自封口的目录。每站要有 `board_observations.json`、`evidence.bag`，以及 JSON 内的 `camera_runtime_profile`。兼容历史 `station_frames.json`、`station.bag`、`camera.json`。

```bash
cd /home/zhuyupei/alicia_wa_full
source .worktrees/protocol-v3-upgrade/devel/setup.bash
OPENBLAS_NUM_THREADS=1 /usr/bin/python3 -sB \
  .runtime/handeye_pair_grasp_20261124_a03/fixed_board_pair/analyze.py \
  "$station_a_dir" "$station_b_dir" --output "$new_result_json"
```

两个目录按时间顺序给出。输出路径须为新文件。程序读取本地文件，校验新 URDF 和手眼原件 SHA256，按时间戳对账 RGB、深度、ChArUco 质量、原 SDK 关节反馈。现代记录中如果 RGB 或深度缺帧，程序会报错。历史拍摄按归档策略仅保存部分图像，报告会单列原始行数和有图像的行数。两站须有相同相机、同一几何配置代次、同一标定板参数。当前采样入口也会核对实际记录的 base_link 到 camera_link 变换与新运动学重建一致。

`rgb_vs_fk_rotation_deg` 和 `rgb_vs_fk_translation_vector_mm` 分别比较相对旋转和相对平移向量。两种方法给出的相对变换方向均为 B 站相机在 A 站相机坐标系中的位姿。RGB 路径为 `T_A_board × inverse(T_B_board)`。运动学路径为 `inverse(FK(q_A) × X) × FK(q_B) × X`，其中 X 为 tool0 到 camera_link 的变换。另报 RGB 板中心在基座系的漂移和板面法线差。

深度对照选用板面中央 60% 横纵尺寸内的有效原始深度，拟合平面并剔除离群点。每帧保存板内有效点数、内点数、平面拟合残差、RGB 和深度板面夹角。双站法线差用无向夹角；有符号距离在同一个 A 站 RGB 板中心沿 A 站深度法线求两片平面的交点差。平面只能检测法线及其方向上的距离。缺少同代深度比例的旧记录仅用于 RGB，如报告中没有 `depth_board_normal_drift_deg` 则视为无深度结果。

每个跨站图像配对都保留原始整数纳秒时间戳、两个归档路径及哈希。基座相机变换、板位、关节与深度拟合保存于 `samples`。同一对实物姿态的多帧不能当作多个独立姿态。程序给出描述统计，诊断不自动接纳模型或签发运动。

同一静止姿态的两个历史采样实际对账 24 × 24 对，RGB 相对旋转差中位 0.0217°，深度法线差中位 0.0865°，见 [历史重复采样复核](archived_repeat.json)。本次 A01 已检查 8/8 组同戳实物图像与 SDK 反馈，见 [本轮第一站复核](first_station_a01.json)。
