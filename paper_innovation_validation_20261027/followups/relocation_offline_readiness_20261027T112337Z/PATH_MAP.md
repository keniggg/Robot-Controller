# 当前来源与读写映射

| 对象 | 原封存/历史身份 | 本轮实际位置与权限 |
|---|---|---|
| 准备版 | /home/zhuyupei/alicia_wa_full/paper_innovation_validation_20261027/sources/rgbd_recorder_prep_20261027T030256Z | /home/zhuyupei/alicia_wa_full/paper_innovation_validation_20261027/followups/relocation_offline_readiness_20261027T112337Z/src/prep，只读执行副本 |
| 接线版 | /home/zhuyupei/alicia_wa_full/paper_innovation_validation_20261027/sources/rgbd_passive_wiring_20261027T062204Z | /home/zhuyupei/alicia_wa_full/paper_innovation_validation_20261027/followups/relocation_offline_readiness_20261027T112337Z/src/passive，只读执行副本 |
| 三份 vendor | context.source_provenance 的完整旧 copied_path 与原 SHA | 各副本 path_mapping.json 的唯一 ID + relative_copy；三份 SHA 均不变，无 basename 猜测或旧路径 fallback |
| 代码布局 | context 旧 code_dir/run_dir 留在 historical/context.json | layout.json 明确相对位置，research_paths 限定本轮绝对写域；实际 __file__ 与 cwd 分离 |
| 新运行输出 | 旧 SanStand run_dir 仅历史来源 | /home/zhuyupei/alicia_wa_full/paper_innovation_validation_20261027/followups/relocation_offline_readiness_20261027T112337Z/runs/prep 与 /home/zhuyupei/alicia_wa_full/paper_innovation_validation_20261027/followups/relocation_offline_readiness_20261027T112337Z/runs/passive |
| 主控日志/系统调用 | 不追加旧日志 | /home/zhuyupei/alicia_wa_full/paper_innovation_validation_20261027/followups/relocation_offline_readiness_20261027T112337Z/runs/acceptance/下各新轮次及 /home/zhuyupei/alicia_wa_full/paper_innovation_validation_20261027/followups/relocation_offline_readiness_20261027T112337Z/logs |
| 临时/缓存 | 不使用旧源码或默认 /tmp 写入 | 各 worker 输出下 tmp/cache/mplconfig；-I -B 禁止字节码写入 |
| 真实默认配置 | enabled=false | 新 adapter_root；disabled_control/disabled_output 均在本轮 runs/passive，未生成真实票据 |
| 开启分支 | 本轮无真实授权 | 仅 synthetic_fixture + simulation_only=true + external_access_allowed=false + 离线守卫生效 |
| 历史封包/采集/迁移/生成入口 | 原文件只读保留 | 新副本对应 main 禁用，不运行旧 FUTURE/NEXT |

完整文件旧 SHA→新 SHA 在 diffs/source_sha_matrix.json；精确映射在 checks/copy_mappings.json、各版 path_mapping.json 与 checks/verified_vendor_origins.json。actual_path_summary.json 和每个 worker 的 actual_python_io.json / syscall 日志列出实际位置。未来整体换根仍须显式重新授权/适配边界，不能把任意根当成写域。
