# 当前装配单次离线手眼诊断 A02

已完成一次且仅一次X-only诊断求解。**候选未接纳、未部署；故障所需大J3/大跨度区域没有覆盖，不能由本报告判定问题解决。** 未连接ROS或设备，未下发动作，未修改正式参数。

## 冻结输入和实际停止事实

28站、每站仅一张原始RGB对应一个实测姿态：18训练、9整站留出、1沿用原近重复排除。11/23与11/24板位分开建立固定板参考。原24站角色逐项保持；s14/s15/s16追加训练；02:53:51被动静止站作为整站留出，90个合格曝光不记成90个独立姿态。

新输入原图按整数纳秒source_stamp精确匹配bag；关节按accepted_stamp逐轴匹配。被动站精确匹配归档RGB和两侧关节消息。所有新图统一原canonical像素中心 `(scaled+0.5)/3-0.5+crop` 重算，camera_link/optical转换只做一次。未把在线旧像素口径的PnP混入训练。

s01、s13均失败/0命令；s17失败/**1命令**，不得当成成功站；它之后的独立被动采样有完整真实证据，按明确授权单列留出。新的wide-rotation s01失败/0命令，未产生已完成roll路线。全部原失败原因保存在approved_inputs.json，不改写原记录。

## 原口径指标（RMS / max）

以下为每个板位对应的**训练参考**下几何一致性，不是量具真值。九点共用一个板位姿，不是九个独立样本。位置单位mm，旋转单位°；法向最大值不能当作真实抓取支持平面门的直接通过结果。

|标定|板位/样本|原点RMS/max mm|中心RMS/max mm|九点法向max mm|旋转RMS/max °|
|---|---|---:|---:|---:|---:|
|deployed|20261123 training n=5|2.254/4.216|2.083/3.906|1.256|0.186/0.289|
|deployed|20261123 heldout n=5|5.247/8.843|4.582/7.666|1.820|0.543/0.930|
|deployed|20261124 training n=13|1.239/2.031|1.097/1.749|1.429|0.156/0.260|
|deployed|20261124 heldout n=4|1.118/1.838|1.019/1.611|1.226|0.189/0.247|
|archived18|20261123 training n=5|1.378/2.500|1.324/2.445|1.063|0.108/0.141|
|archived18|20261123 heldout n=5|1.649/2.466|1.659/2.467|1.971|0.276/0.488|
|archived18|20261124 training n=13|1.151/1.476|0.913/1.273|1.320|0.176/0.212|
|archived18|20261124 heldout n=4|1.150/1.423|0.972/1.267|1.099|0.154/0.207|
|new|20261123 training n=5|0.937/1.483|0.843/1.378|0.897|0.117/0.144|
|new|20261123 heldout n=5|1.569/2.760|1.098/1.818|1.352|0.355/0.633|
|new|20261124 training n=13|0.992/1.816|0.862/1.568|1.400|0.161/0.213|
|new|20261124 heldout n=4|0.969/1.620|0.899/1.441|1.312|0.146/0.187|

新X改善两组留出中心误差，部分法向或旋转指标没有同步改善。不能用单项或训练误差选定部署。

## 数值与覆盖

- 单次 `least_squares`，唯一初值为现用X；6参数，关节零位、URDF、相机K/D、权重保持原定义；8次函数评估，退出状态2（ftol），原始退出码0。
- 相对现用X平移偏移 **10.295919 mm**，旋转 **2.432382°**。这是优化参数差，不是实测相机安装变动。
- 初始/解点均数值秩6，条件数26.94/26.91；两种有限差分步长结果一致。最弱方向仍以X_z平移为主；局部单位噪声灵敏度约8.5mm，不是统计置信区间。满秩不能保证故障区有效。
- 11/24实测J3范围3.867–11.338°，跨度7.471°；11/23全组最大J3为23.291°。当前训练相对旋转最大约5.828°，旧组训练最大16.644°。尚未覆盖历史故障的大J3终点。
- 45°/跨度30°属于先前自行选定的实验覆盖目标，不是用户/正式资格硬门。本次明确授权在覆盖未齐时做诊断计算，candidate中固定 `coverage_incomplete=true`、`acceptance_eligible=false`。
- 历史故障外部回放在X冻结后由主代理另行完成，不向本求解反馈调参；本次不再拟合。

## 可复算交付

- `FROZEN_PLAN.json`、`approved_inputs.json`：原始绑定、角色、失败排除和原图身份。
- `diagnostic_execution_authorization.json`：本轮单次诊断授权及输入hash，不是发布凭据。
- `pipeline_diagnostic.py`、`diagnostic_derivation.patch`、`frozen_math_helpers.py`：独立派生代码。差异仅诊断覆盖记录/标记及额外数值留证，原measurement/solver判据不变。
- `result/canonical_observations.json`：28站规范观测；`candidate_frozen.json`：唯一新X。
- `result/per_station_comparison.json`、`summary.json`、`coverage_diagnostics.json`、`identifiability.json`：逐站、分组统计和可辨识性。
- `prepare.*`、`fit.*`：实际stdout/stderr与原始退出码，两阶段均0，stderr空。
- `integrity_checks.json`：独立重算残差目标28.930503930768104与保存值一致；候选/清单/代码hash、28站角色及正式四份绑定源前后相同。

候选SHA256：`e690a00a7daee36efd057818c419e8a749a435687ea0a8c02dd73f876ee762dd`。

## 实际命令

```bash
source /opt/ros/noetic/setup.bash
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 ROS_MASTER_URI=http://127.0.0.1:1
.worktrees/protocol-v3-upgrade/tools/with_local_realsense_sdk.sh python3 -sB .runtime/handeye_diagnostic_current_mount_20261124_a02/prepare_inputs.py
.worktrees/protocol-v3-upgrade/tools/with_local_realsense_sdk.sh python3 -sB .runtime/handeye_diagnostic_current_mount_20261124_a02/pipeline_diagnostic.py --fit .runtime/handeye_diagnostic_current_mount_20261124_a02/approved_inputs.json --completion .runtime/handeye_diagnostic_current_mount_20261124_a02/diagnostic_execution_authorization.json --output .runtime/handeye_diagnostic_current_mount_20261124_a02/result
```

以上为已执行记录，**不要重跑同一结果目录**。原旧冻结方案、旧授权和旧结果未覆盖；原大bag只读取指定索引话题，所用图像载荷有SHA，未宣称本轮重新审计所有大bag字节。
