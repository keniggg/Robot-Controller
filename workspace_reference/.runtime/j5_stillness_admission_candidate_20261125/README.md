# 自动抓取启动前停稳检查候选

J5 的摆动出现在手动持位和自动到站持位。当前任务入口只检查使能和新鲜的方向性响应，停稳检查发生在轨迹结束后。两类检查承担不同职责。候选将同一套实测停稳条件补到自动抓取入口，避免在已经摆动时接受新的抓取任务。

- 适用于现有要求实测使能确认的配置，包括原有允许的补视响应确认分支。读取当前控制周期中的独立编码器反馈，沿用 `motion_settle_min_sec=0.8` 和 `motion_settle_position_epsilon_rad=0.0025`。同一套判据也检查反馈消息来源坐标域、时间戳、新鲜度、连续性和六轴数据。
- 在 `start_cb` 拿到启动锁和原计划锁后才取反馈快照。快照不合格时，在读取并改变计划水位、冻结计划或占用执行槽之前返回 `ACTUATION_START_NOT_STATIONARY`。原来的手动所有权、补视确认、请求校验和运行后停稳检查保留。
- 候选只阻止新的自动抓取接管。手动持位、已下发的保持帧、关节速度和使能均未由此改动。物理振荡的根因与修复效果仍待现场核实。

## 离线证据

| 检查 | 结果 |
|---|---|
| 模拟已确认和原允许补视确认，真实调用候选 `start_cb` | 停稳的继续原流程，摆动的在占用执行槽前拒绝 |
| 样本缺失、时间跨度不足、陈旧、上个控制周期、重复、数据断层、坐标域无效或配置非有限值 | 全部拒绝 |
| 等待计划锁期间编码器开始摆动 | 新快照在取得锁后拒绝 |
| 自动摆动轮次 `20261125T052458.959668Z_92248c13c72f4bcfb8fc42e1d86504fb` 的到站窗口 | 使用原始记录的六轴，拒绝 |
| 自动停稳轮次 `20261125T081401.648653Z_5425fb3e127c4088800c16ef4347290f` 的到站窗口 | 使用原始记录的六轴，放行该快照 |
| 最新手动复现 | 只保存了 J5，其他轴使用固定值作为保守夹具。25 个可评估窗口均拒绝，其中 12 个因摆幅超限，13 个因连续反馈证据不足 |
| 原停稳与抓取阶段回归 | 原 14 例直接绑定隔离候选，全部通过 |

自动录包的夹爪位置在夹具中固定为合法常量。两份自动对照的六轴位置来自实际记录，停稳判据只比较六轴臂关节的变化。测试通过共 32 例，退出码为 0。使用真实候选 Python 模块和 ROS 消息类，执行与节点、运动及服务均由离线夹具拦截。运行器明确禁用 Python 套接字的连接、绑定、查询和发送。本次未部署、运行 ROS 节点或操作设备。

在项目根目录检查应用性和复跑夹具。

```bash
j5_stage="$PWD/.runtime/j5_stillness_admission_candidate_20261125"
git -C .worktrees/protocol-v3-upgrade apply --check "$j5_stage/automatic_start_stationarity.patch"
source .worktrees/protocol-v3-upgrade/devel/setup.bash
PYTHONNOUSERSITE=1 PYTHONDONTWRITEBYTECODE=1 PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 OPENBLAS_NUM_THREADS=1 \
  /usr/bin/python3 -sB "$j5_stage/run_offline_tests.py"
```

[应用补丁](automatic_start_stationarity.patch) · [测试日志](pytest.log) · [JUnit](junit.xml) · [源码及输入核对](verification.json)
