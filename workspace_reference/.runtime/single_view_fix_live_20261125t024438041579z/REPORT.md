# 首段修复加载与本次单次补视实物任务

本次用户回执：“已经对准了目标物，WSL 预测服务开启，首段修复批准加载”。已完成五份已审核源码落地、两计算节点重载及一次正式录制抓取。**实物结果为失败：补视运动、新观测资格和近场接触计划生成完成，接触站位交接失败；未执行近场预抓取运动、下降、夹爪闭合或抬升。已恢复 GUI 手动，原正向使能确认保持。**

## 已落地的首段修复

- 正式根：`/home/zhuyupei/alicia_wa_full/.worktrees/protocol-v3-upgrade`；分支 `fix/unknown-motion-timing-20260923`，HEAD `6c6c9146b78648c36d3ca6935cbb214023e85b56`。
- 依据 `bilateral_view_recovery_20261125t015448z/FINAL_SINGLE_VIEW_CANDIDATE.json`，只替换 visual/remote/task 三份，新增 bilateral_unresolved_observation/plan 两份。前后哈希、原权限与原字节备份见本 SSD 目录 `backups_verified.json`、`originals/`、`SOURCE_LANDED.json`。
- 五份正式字节与已测试候选相等；原其他未提交状态、暂存区不变，没有切换分支、提交、重建或改配置。
- 首次落地审计断言遗漏两条获准文件的新增 tracked 修改状态而退出1。五份写入均已完成；失败回执保留。独立核验确认新增状态仅对应这五个授权路径后，另存 `SOURCE_LANDED.json`，未重新覆盖或隐藏错误。
- 正常关闭规划/任务节点时，曾遇 XML-RPC 连接拒绝。只读核实旧规划进程已退出、旧任务仍在后，完成任务正常关闭并启动新计算进程，原异常和协调结果另存 `reload_shutdown_reconciled.json`。
- 新规划 PID20346、任务 PID20347；驱动18085、硬件18086、网关18097、GUI18131、相机18100等原实例保持，完整参数摘要重验一致。`RELOAD_COMPLETED.json` 保存本周期 `CONFIRMED:MEASURED_DIRECTIONAL_RESPONSE`。
- 采用用户30组手眼参数与配套 URDF、本地8004验证服务、WSL8000预测服务、unknown/observe_return，补视上限仍1。WSL健康响应200，模型已加载、CUDA可用、协议及候选字段由原入口核验。

## 同一运行的原始进度

实物记录 ID：`20261125T025051.773630Z_8e90e602a4ad458b8c06137f3ffc5b87`。UTC目录时间对应客户端洛杉矶时间2026-11-24 18:50:51起；所有时间关联来自原记录，不将其当成新许可。

| 同一运行阶段 | 直接证据 |
|---|---|
| 初始信息不足，原算法转补视 | request2、观察计划 `c32e80fd6ab9b317bc841462`；一侧已有约10.27–13.26mm，另一侧约0.75–1.13mm；不是双侧均未分辨分支 |
| 抓取入口实际调用 | runner.log记录 `GRASP_START_CALL`，新selection generation2 |
| 补视真实运动完成 | 唯一arm action goal `/motion_gateway-1-1795575082.112`，36点、36.23545943秒；同ID result状态3、error_code0 |
| 到位稳定与新观测 | 10个独立accepted样本稳定；新测量三源1795575119508002281 / 1795575119774041175 / 1795575120042638778；两参与方资格确认，进入near_field |
| 新接触计划 | `c047e24da28426a195a8f13f`，1795575146.461508源时刻任务接纳并准备近场预抓取 |
| 第一项未完成的交接 | 接触站位prepare收到unknown/remote否定ACK；任务以 `CONTACT_STATION_HANDOFF_FAILED: CONTACT_STATION_ACK_REJECTED: CONTACT_STATION_PRODUCER_CONTEXT_CHANGED` 结束 |
| 封口与手动交还 | runner退出6；recorder关闭bag，record state=complete/result=failure；manual_return.passed=true，SDK样本稳定、无活动action，未发失能 |

袋中仅一条机械臂trajectory goal/result，没有hand trajectory；日志“moving 6D near-field pregrasp”是动作提交包装前的状态，不能冒称该近场动作已执行。首段新增策略本轮不适用，不能把本次前段推进写成它的实机分支验收；它仍有此前冻结输入和640项离线依据。

## 新失败的更早首因

本轮 `contact_station_handoff_events.json` 保存从关闭bag提取的83个原始状态/交接事件：

1. 帧1795575146176347017于1795575146193931102开始处理，属于仍在contact_replan的在途图像。
2. `/grasp/state` 的 `MOVE_PREGRASP / planning 6D near-field pregrasp` 录制时刻为1795575146503951072。
3. 1795575146509131669的first_loss诊断已经记录 `perception_failure: observation_arrival_station_invalidated_before_publish`；更内层计时字段明确 `arrival_station_invalidated_reason=station_compute_wait_owner_changed`。两记录时刻相差5.180597ms，不能以此替代未采集的内部回调准确时刻。
4. 接触prepare的原始stamp为1795575147887318849，比first_loss晚1378.187180ms。两端ACK均拒绝上下文，故交接报错是先前目标丢失的后果，不能把ACK本身当成最早原因。

候选机制：原 `station_compute_wait_producer.py` 的所有者检查和随后的绑定读取没有与阶段回调共用完整原子范围。回调可在检查中途正常退休PLAN_PREGRASP的注册并切到MOVE_PREGRASP，正在处理的图像却读取了混合前后状态，抛出通用owner_changed，继而永久移除站位marker并标失目标。现有分段日志支持此时间关系；并发夹具证明此机制可发生，未声称精确重演全部在线线程内部顺序。

两项11/20仿真移植文件仍保持此前批准字节。本次新的竞态候选不修改None遮罩或控制器参考逻辑，也不把首段五文件更新推断为此旧模块竞态的来源。

## 隔离并发修复，尚未加载

候选：`handoff_candidate/station_compute_wait_producer.py`，正式目标同名。仅在 `_station_compute_scope` 和 `_station_compute_reference_lifetime` 两处公共验证入口使用已存在的reentrant input_lock，调用原逻辑；阶段/状态退休回调使用相同锁。原28个函数体的AST逐项一致，谓词、期限、错误分支和原丢弃已退休帧流程保留。

| 证据 | 结果 |
|---|---|
| 原源码、两个合成并发窗口 | 2失败，退出1，复现同名 `station_compute_wait_owner_changed` |
| 隔离候选、相同窗口 | 2通过，退出0 |
| 候选相关组合，包含两复现例 | 165通过、0跳过/失败/错误；pytest37.15秒，退出0 |
| 离线边界 | 无网络、设备或子进程访问尝试；加载路径为隔离候选 |

旧回归覆盖手动、epoch、selection、相机、真实运动、过期和失败交接等拒绝条件；本轮不是完整源码回归。候选扩大了现有锁的覆盖范围，在线等待/资源影响和实机交接尚未验证，不能自动部署。

- 正式当前SHA256：`98340a11612c587779e9cae5708d69b18574fa2686e727f5d9a1c3ac84a1b4d6`。
- 拟用候选SHA256：`8ad7c0d7fc01bd1893a4a8aa94c5a39f211399a4e02d384cb5e4bef1607c78bf`。
- 差异 `handoff_atomic_read_candidate.patch` SHA256：`31abcde5c20d95d83524a229cebd32bd2afa568dbcb35e19bb954de37f5d972a`。
- 本轮已批准的五份首段文件保持落地状态；此额外候选仅在独立目录，待新的明确加载许可。一次实物尝试已经结束，没有自动启动第二次。

## 原件和恢复

本轮SSD回执根：`/home/zhuyupei/ssd_data/实验记录/Robot-Controller/maintenance/single_view_fix_live_20261125t024438041579z`。实物原件位于同SSD根 `grasp_records/20261125T025051.773630Z_8e90e602a4ad458b8c06137f3ffc5b87/`。

回退已落地五文件须逐项先验证目标仍等于SOURCE_LANDED中的候选哈希，再恢复 originals/ 中三份原字节及原权限，撤下本轮两份新增辅助文件；若目标后续改变不得直接覆盖。回退和重载是后续操作，本报告没有执行。源代码、补丁、离线测试入口及哈希索引保留项目运行目录；SSD保存原始实验结果和回溯说明。
