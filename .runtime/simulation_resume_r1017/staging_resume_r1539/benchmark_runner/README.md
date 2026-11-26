# 有限传输微基准外壳（准备版）

未执行此文件，也未启动服务、物理或算法重放。根代理审阅 payload/preparation 后执行。

`run_transport_microbenchmark.py` 默认 `plan`，只核对输入并打印计划。显式 `run` 才向经核验的 SSD 新目录写入冻结 criteria/test manifest，随后依次运行 `collect` 和 `execute` 两个隔离子进程；任何失败均停止，无重试、删结果或选优复测。

来源为实际 1521 清单，控制仍是 1513 恢复授权及 1539 继续回执。新 test manifest 仅添加已审 staging benchmark 代码，不修改旧 manifest，不代表候选上线。记录根不可更换或回退。输入是来源可追溯的**重建传输 fixture**，不是原始 wire 捕获、算法重放、物理推进或完整抓取。

资源取 CPU 6、7，一个基准 worker，按无竞争与固定竞争两层分别顺序 ABBA。外层采集最多 20 秒、执行最多 90 秒，payload 最多 60 秒；固定迭代和帧字节上限在 criteria 冻结。采集只证明用例清单，实际执行独立保存。保存 stdout、实际命令、imports、隔离结果、全部正负控及测量结果。总输出 64 MiB 是**事后核对界限**，不是实时磁盘配额；payload 应限制帧/缓存/单文件与计时循环。

`all_passed` 只表示协议与覆盖通过。是否值得进一步任务对照另外判断：固定竞争的 ABBA 中位墙钟至少改善 10%，无竞争中位墙钟不回退超过 5%。此筛选不代表统计显著性、端到端提速、实时达标或自动接入。无收益也完整保留结果。

调用形态（最终 preparation 路径与 SHA 由根代理核对后替换）：

```sh
python3 -B -s /home/zhuyupei/alicia_wa_full/.worktrees/protocol-v3-upgrade/.runtime/simulation_resume_r1017/staging_resume_r1539/benchmark_runner/run_transport_microbenchmark.py plan --preparation /absolute/reviewed/PREPARATION.json --expected-preparation-sha256 EXACT_SHA --output /home/zhuyupei/ssd_data/实验记录/Robot-Controller/maintenance/simulation_supplement_completion_20261109T041430Z/handoff_microbenchmark_r1541
```

审阅计划后将 `plan` 改为 `run`。运行目录必须全新；不得复用失败目录。
