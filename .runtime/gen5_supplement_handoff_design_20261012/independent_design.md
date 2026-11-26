# GEN5 第二补视交接阻塞：独立修复设计（未实施、未部署）

本片段仅记录代码审阅结论与下一次离线工作的验收要求。未修改生产源码、未调用 ROS、未授予或提交新运动；本轮一次自动抓取授权已使用。

## 已证实的交接缺口

`observe_return_task.py::_before_near_field_terminal_recovery` 当前顺序为：下一视角 session ACK → 发布 `MOVE_PREGRASP` → gateway admission → 冻结下一视角 plan/session → 基类规划服务 → strict executor 内 `_observation_measurement_begin` → 两方 measurement ACK → 原执行复核 → 物理提交。

`station_compute_wait_producer.py` 收到 `MOVE_PREGRASP` 即注销站位 registration。GEN5 当前源 `1791790874996427297` 当时仅约 0.404 s，旧参考 `1791790874595781326` 却已约 0.80467 s。现有退休分支重新检查旧参考 0.8 s，遮住了当前已获准计算帧尚有效的 completion，导致 `source_exceeds_existing_frame_limit`。

仅允许丢弃这帧不能闭环：下一帧 registration 已为空，arrival gate 回退检查旧参考 0.8 s；后续 executing measurement 接收端也两次检查冻结参考必须小于 0.8 s。因此不能把“discard 不再报错”作为修复验收。

## 建议的最小完整方向

修复交接所有权的时序，在旧站位仍可产生真正新测量时完成下一 lease 的冻结与双 ACK，然后才撤销旧站位并进入 MOVE。继续使用现有 `executing` 的无几何、无运动权限语义；它原本就是物理提交之前的身份冻结阶段。

建议成组调整：

1. 补视 metadata admission 留在精确的 `PLAN_PREGRASP` + `admitting supplemental observation view` 标签。Gateway 目前在 `observe_return_gateway.py:279,303` 硬要求 MOVE，所以必须同步改这两个 admission 条件及对应测试，不能单独移动 task 的 `set_state`。Gateway 仍只提交完整 plan/session 元数据，保留所有 plan、origin、epoch、期限和前后视角证明，不提交硬件动作。
2. 在原有受锁的旧计划复核、下一计划冻结及本地 session 替换之后，仍在 PLAN 状态下调用下一计划的 `_observation_measurement_begin`，获得 unknown/remote 两方精确 ACK。只有成功后才进入 MOVE 和原规划/执行流程。此时 producer 保留正常注册与 RGB-D 更新能力；成功 executing ACK 才消费旧站位。
3. 对“旧参考刚过期，但已及时准入的当前帧仍在原 completion deadline 内”保留一个有界、绑定精确 next lease 的等待：不 ACK 旧参考，不移动其时间戳，不跳过任何测量判定。让该帧按原门限完成并提交真正 READY 后，再用新的 <0.8 s 参考走原 executing freeze。等待截止不得晚于已存在的该帧 completion、phase、session 以及双方请求接收限制；ROS/monotonic 双时钟均保持。若当前帧不再合格或出现实际目标/站位故障，立即失败。
4. strict executor 复核并消费同一个已 ACK 的请求，精确匹配 lease/session/view/plan digest/control epoch；不得第二次 `_begin`、续期或重新冻结身份。保留现有 bound-plan、执行者、轨迹、碰撞、实测执行门禁。任何 ACK、gateway、freeze、规划或执行前复核失败，都必须 revoke 已准备 lease，即使 `submitted=False`。

第 3 点需要明确实现本地 admission/prepare 状态及锁顺序，不能靠 sleep/retry 忽略异常。它不必新增 wire-level `prepare` 枚举：现有 `executing` 协议已表达无运动的预提交冻结，remote 也已有等待完整 fresh source join 后 ACK 的 admission。但保持 gateway 与 task 当前阶段顺序完全不变时，就无法通过简单移动现有调用消除窗口；若不采用上述同步调整，则需要新增经过双方验证的 prepare/commit 协议，工作量更大。

这是待实现的设计，尚未证明全部回调顺序兼容；不得因此直接部署或恢复动作。

## 必须通过的离线验证

- 精确回放 GEN5 的三个时间点；补视握手期间旧参考跨 0.8 s，当前帧仍在原 completion 内；最终 ACK 必须来自真正新 READY，随后完成第二视角 arrival 的三源 qualification。只测试 retired discard 不足。
- 覆盖 task state、phase、session ACK、RGB-D 完成、两方 executing ACK 的各类交错；包括没有 in-flight frame、ACK 延迟、部分 topic join、缺帧。无新测量不得 ACK，无双 ACK 不得物理 submit。
- 原帧 0.8 s、原 completion、原 60 s phase、session 及 monotonic 任一到期均失败，不能建立新窗口。验证请求重复/迟到不续期，旧参考与来源时间戳不改写。
- manual、epoch/selection/plan/session/配置改变、失目标、真实关节移动及 out-and-back、缺少 SDK bracket、源/支持面不合格，均保留原失败/撤销，不能被 discard 或等待吞掉。
- 验证 freeze 后 ACK 失败、gateway 拒绝、规划失败、bound-plan 被撤销时仅 revoke、零 submit；正常路径恰好一次 begin/双 ACK、一次物理 submit。当前 source、reference、marker、registration、token 的对象身份和锁顺序要有并发回归。
- 首次观察、return、contact station handoff 保持原行为；不借本次修复扩展到其它运动阶段。
