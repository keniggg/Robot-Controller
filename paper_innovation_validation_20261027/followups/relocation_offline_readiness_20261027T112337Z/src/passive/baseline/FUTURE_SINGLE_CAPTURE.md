# 未来单次实际采集命令：本次不执行

前提：用户另行授权ROS订阅/实际采集，确认预算，并补齐UNFINISHED.md中的生产侧证据与伴随流接线。当前入口是待验收原型；既有节点必须由用户既定流程准备，命令不启动相机或机械臂、不切预设。来源模式不同只记录差异，不改设置。

将确认后的整数预算另存为capture_plan.confirmed.json，字段至少包含confirmation="confirmed"、warmup_pairs、analysis_pairs、target_mode和target_preset。不要直接将建议30/150写成已确认。准备全新场景父目录和SanStand日志目录；这些准备步骤本次也不执行。

```bash
OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 /usr/bin/python3 -I -B "/home/zhuyupei/alicia_wa_full/tools/experiments/rgbd_recorder_prep_20261027T030256Z/live_once.py" \
  --plan "/home/zhuyupei/alicia_wa_full/tools/experiments/rgbd_recorder_prep_20261027T030256Z/capture_plan.confirmed.json" \
  --output "/home/zhuyupei/alicia_wa_full/picture/rgbd_upstream_sessions/scene_NEW_CONFIRMED_ID/view_A" \
  --log-root "/media/zhuyupei/SanStand/实验记录/Robot-Controller/maintenance/NEW_CONFIRMED_CAPTURE/ros_log" \
  --allow-existing-ros-subscription --timeout-sec 60
```

代码中的pending计划会在任何ROS导入前返回NOT_STARTED；不自动取180帧。确认后按首批收到的RGB事件固定边界，保留预热和分析全部输入，未完整匹配不挑后续容易帧替代。原生/处理后分开，实际source counters和初始状态缺失时unknown。失败停止，不自动改条件再试。不声称帧或相邻像素独立。
