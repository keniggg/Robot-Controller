# 请求 21 的离线补视候选回放

本夹具重建实物记录 `20261124T062039.820252Z_eb643972795f48b19e40b03fa7f4e8b4` 的请求 21，调用当前工作树的 `generate_reachable_observation_views`。程序只处理已有文件。原始 `keyframes.bag` 的 SHA256 已复算为 `b772d392b5070a5aa4dd5db73796302989013a391d950972c096ca9a0f22501a`，与同目录 `manifest.json` 相符。

## 运行

```bash
cd /home/zhuyupei/alicia_wa_full/.runtime/handeye_downstream_20261124/replay21
source /opt/ros/noetic/setup.bash
source /home/zhuyupei/alicia_wa_full/.worktrees/protocol-v3-upgrade/devel/setup.bash
export PYTHONDONTWRITEBYTECODE=1 OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
/usr/bin/python3 -sB fixture.py --output new_run.json
```

输出路径必须尚未存在。`build.py` 可从原始 rosbag 重新构造 `inputs.npz` 和 `inputs.json`。若要测试另一份候选，可导入 `fixture.load_kwargs()` 在本机调用对应候选函数。

## 输入及边界

- 请求 21 的采样时刻为 `1795501246697971105` ns，代次 7，目标 `g5-t8`，目标 epoch 8。同一时刻对齐彩色、深度、掩膜、目标、检测就绪消息及物体几何，使用包中该时刻的 TF 和静止实测关节，重建出 89,033 个支撑点。`inputs.json` 记录 8 个数组逐项内容 SHA256 及模型 SHA256，读取时校验。
- 请求 21 的原始完整审计已被后续请求覆盖。初始缺面证据和部分搜索参数从相同锁定目标、相同代次的请求 208 补取；在当前袋中可复算的初始投影棱柱、锚定时间、有效像素域和相机签名已逐项与该审计匹配。物体姿态从 `ObjectGeometry` 消息的四元数重建，原始浮点轴矩阵的逐字节同一性未获证实。
- 请求 208 的采样时刻超出录制结束时间。该请求的原始实测支撑点和逐像素输入不能从本夹具补出。
- 本地 `baseline1.json` 记录的原 FK 提案搜索共 6 个方向、72 次尝试、0 个候选。38 次在目标 OBB 画幅预检被拒，另 34 次到达原终点检查。耗时 4.704 秒。该函数的候选仍需由正式调用方完成路径与控制检查。
