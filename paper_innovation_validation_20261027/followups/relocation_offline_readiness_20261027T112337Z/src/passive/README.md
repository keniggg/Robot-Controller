# 独立研究副本源码：passive

本副本只用于论文创新点的离线可行性验证，正式抓取流程不得读取或使用本研究方法。原 sealed 源码仍在研究根 sources/ 下只读；旧 README/context/SHA 原件在本副本 historical/ 中保留。

- frozen_helpers.py 通过 path_mapping.json 的完整历史 copied_path 身份与原 SHA 解析当前 vendor，不按 basename 猜测，不回退旧副本。
- layout.json 是显式相对路径布局；research_paths.py 同时固定本轮 followup 写入边界。换工作目录不改变装载位置；未来再迁移必须显式适配该边界，不能静默放宽。
- 模块、源码和配置只读；本版输出在 `/home/zhuyupei/alicia_wa_full/paper_innovation_validation_20261027/followups/relocation_offline_readiness_20261027T112337Z/runs/passive`，worker 的日志、临时目录和缓存进一步限制到各自输出目录。
- worker_runner.py 和 run_offline_suite.py 只运行带离线守卫的验收。真实 ROS/SDK/模型导入、外部网络和未批准子进程被拒绝。测试均使用 -I -B，异常受控返回，不调用 Ubuntu apport 扩展异常钩子。
- recorder 保留六平面、同帧身份、深度单位、几何、滤波/owner 证据和计数语义，仅适配存储域。真实 live_observer 写入关闭；历史采集、封包、迁移、生成入口在本副本禁用。
- 本版 run_offline_suite.py 是新离线入口，不调用封存 full_r4，不追加旧日志。旧 source_provenance 及 SHA 作为历史身份保留，不作为实际读写路径。

只读查看当前解析布局（不启用任何设备）：

```bash
/usr/bin/python3 -I -B /home/zhuyupei/alicia_wa_full/paper_innovation_validation_20261027/followups/relocation_offline_readiness_20261027T112337Z/src/passive/run_offline_suite.py --describe
```

后续必要离线复验使用新唯一 --name。已有验收通过时不无故重复。真实设备配置保持关闭；passive 版只有明确 synthetic_fixture、simulation_only=true、external_access_allowed=false 且离线守卫生效时才允许开启模拟分支。旧未来采集命令不可使用。

运行结果与性能数字不写入源码说明，见本轮 `runs/README.md`。本轮禁用目录约束与未来研究方案见外层交付说明。
