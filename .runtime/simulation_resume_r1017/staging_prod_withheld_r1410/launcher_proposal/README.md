供 root 审阅的有限 B 对照编排稿；未运行代码、未写 SSD、未启动服务或物理任务。原 A 编排与证据均未修改。

唯一实验因子是初始目标 world-y 平移 +0.010m：使用原1344预先选定的 B 初始化、1302/B零步进几何证据及同一world文件。B场景历史1356曾以旧AST候选通过；本次测试普通生产候选1382在该场景的实际链路，不称场景从未测试。

保持 source1403、生产候选record、模型、2×速度、首450帧缺测、时钟、所有检查与其他已启用候选精确一致。原1404共246项检查及1400七例资格直接复用，不重跑、不记为本次新完成：本轮 fresh_qualification_case_count=0、retained_qualification_case_count=7、qualification_reexecuted=False。原资格记录自身仍保留当时fresh7的真实事实。

引用区分：previous/paired_control_review=新A1395（source1403、实际29/29）；baseline_review=历史B1357（source1341）；retained_original_a_review=历史A1349（供原资格43项清单回溯）。新运行不继承任何历史PASS结果。

root将四份Python稿复制至B后执行：

1. `prepare_production_withheld_r1410.py` 冻结独立master/runtime、空owned registry、精确master/source哈希的手动暂停helper。
2. `launch_production_withheld_r1411.py` 只启动唯一B，先核对同source和Q、实际A29/29、当前控制与资源。按固定deadline1418的binding核对原request1405、精确helper/registry、active timer及B所属行。新CUDA/R5会话实际注册并完成历史推理往返后才提交物理任务。
3. `load_production_withheld_r1416.py` 独立读取本任务cgroup与进度，按原1GiB存储reserve契约请求停止。
4. 停下后用root审阅的 `review_production_withheld_r1415.py --case B` 审计和关闭所属数据服务。

所有元数据仍绑定用户原截止2026-11-13T20:42:49Z及request1405精确SHA；1418只扩充有限所有权覆盖，没有延长期限。新激活前预留1845秒，task提交前预留1750秒；手动暂停仍先锁PAUSED。驻留窗口/Windows监听器不受控制。

`withheld_launcher.patch` 对比实际root最终A编排；`DRAFT_PREPARATION.json`记录两端SHA与AST/compile检查。root仍须核对新reviewer文件存在、冻结后再运行。仅闭合阶段验收，无真机、抬升或实时通过声明。
