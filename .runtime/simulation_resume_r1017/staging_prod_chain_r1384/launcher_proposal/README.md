此目录仅为 root 审阅的主机编排稿，未运行、未写 SSD、未启动任何服务或物理任务。

依赖固定为 source1403 / loader checks1404 / fresh qualification1400。只有 `production_candidate_record` 选择普通生产候选模块；旧 `--contact-geometry-baseline-candidate` 从实际 argv 删除。模型、2×速度、场景、首450帧输入缺测、其他已有候选、源时钟与每步检查保持旧 A 的精确参数。

root 将四份 Python 稿复制到 B 的对应文件名并单独冻结后，执行顺序为：

1. `prepare_production_chain_r1390.py`：核对已通过检查/新7例资格，冻结单 A master/runtime（分开以避免哈希自引用）、空 owned registry；由模板生成精确绑定当前 master/source SHA 的 `manual_pause_production_r1390.py`，并保存 owner_binding。
2. `launch_production_chain_r1391.py`：核对来源、owner/pause、资源与参数，登记唯一任务，创建新 CUDA/R5 会话，等待实际新注册及 CUDA 历史帧往返；运行只读 `a_physics_run plan`，再次核对剩余真实预算与worker时效后启动唯一 world owner。
3. `load_production_chain_r1396.py`：启动后独立采样已登记 task cgroup 和进度，无物理步进。低于原1GiB reserve时只写原 display_stop 契约。
4. 任务停下后使用 root 审阅的 `review_production_chain_r1395.py --case A` 进行审计与所属数据服务封口。

暂停入口采用原1373实现的有限、同Invocation/PID/argv来源核验，仅将允许范围缩小为新单 A master 和 `simulation-production-full-chain-r1394.service`。窗口/Windows监听器不受控制。先锁PAUSED，再保存和停止已登记的Ubuntu任务及数据服务；没有自动恢复。

新资格含7个实际新用例和31个历史模型控制引用，未把原43源资格或原29/29历史任务重新标成当前源码通过。当前阶段验收到双侧受力闭合及 no-lift 终止交接，仍不代表真机、抬升、原生产成功消息或实时验收通过。

静态检查仅 AST parse；尚无实际执行结果。各文件 SHA 见 DRAFT_PREPARATION.json。

本次新用户限时绑定：`deadline_r1405/request.json` 的精确SHA引用，截止 `2026-11-13T20:42:49Z`；control、master、runtime、launch、render与owner metadata透传相同request。主机时间达到截止即拒绝下一步；新激活前至少预留1845秒（95秒依赖等待＋1750秒任务service上限），真正提交task前再次预留1750秒。自动保存暂停timer由root独立设置，编排稿不自建timer。手动暂停仍先锁PAUSED并取消待执行的timed request，防止自动恢复。
