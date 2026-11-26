# 单次补视候选独立静态审查

时间：2026-11-25T02:27:40.858757+00:00

**结论：未发现本次单次修订增加实际补视次数或降低真实接触门限的静态差异。候选允许实际 v2/max=1 配置下提出第一且唯一的探索视角；已用完一次时，原 remote/task 的追加补视拒绝分支保持原字节。该结论只针对隔离候选，不是部署批准或完整抓取通过。**

本审查只读取七份候选、旧候选、正式源码和既有离线回执，新增本报告与 JSON。未导入业务入口、运行测试、连接 ROS/设备或修改候选。

## 相对上一份隔离候选的实际改动

| 文件 | 实际改动 |
|---|---|
| bilateral_unresolved_observation.py | 剩余预算要求与证明字段由 2 改为 1；completed 必须仍为 0 |
| bilateral_unresolved_plan.py | 接纳原规则合法预算 1–3，不再额外要求至少 2；仍与证明绑定预算逐项相等 |
| observe_return_remote.py | 初始绑定显式接受 v2/max1；活动会话、后续阶段和诊断模式仍不进入；更新说明 |
| observe_return_task.py | 与旧隔离候选逐字节一致 |
| observe_return_visual.py | 与旧隔离候选逐字节一致 |
| 两份 test 文件 | 默认夹具改为 max1、负例改为零预算、增加用完 max1 后原 remote 拒绝补视的用例 |

没有在候选中设置 max=2/3，没有写配置，也没有增加未计数的补视路径。原首个视角仍记 `view_index=1`。

## 与正式单次语义的核对

正式启动所选 max=1 的历史核对见同目录 `history_one_view_configuration.md/json`。本次为适应这项已选语义移除了此前候选自行附加的“至少剩余两次”条件，而不是将多次配置认定为正确默认。

相对正式源码，本候选确实改变一处**观察候选预测策略**：双方独立实测高度都不超过该源深度不确定度、没有正的公共带、样本与来源完整且还未开始会话时，允许按整体高度预测一次单侧探索收益。它没有把原弱测量改成强测量，也没有声称获得公共接触带。单侧已有充分高度时继续使用旧 opposite-span cap；原有正公共带、精度补视以及不适用输入保留旧分支。

任务在 bootstrap gateway 操作前和 begin/origin capture 前都重验来源、当前预算及 selected gain 使用的不确定度；新观测仍回到原注册和接触规划。

以下原函数与正式源码逐字符相等（使用 AST 定位后比较源文本，没有执行）：

- `observe_return_remote.py::_observe_return_prepare_supplement`：相同；正式行 1271–1357，候选行 1312–1398。
- `observe_return_remote.py::_contact_yield_measured_opportunity`：相同；正式行 405–443，候选行 432–470。
- `observe_return_remote.py::_observe_return_near_field_cb`：相同；正式行 1683–1850，候选行 1724–1891。
- `observe_return_task.py::_before_near_field_terminal_recovery`：相同；正式行 1378–1511，候选行 1384–1517。
- `observe_return_task.py::_coordinated_observation_views`：相同；正式行 1289–1295，候选行 1295–1301。

## 必须保留的证据边界

1. **≥3 新体素不是所有接触执行的统一硬门。** 原 `active_observation_policy.py:25–44,111–126` 用该门限认定 registered information gain，供再次补视等证据使用。正式 `observe_return_remote.py:1817–1850` 计算后保存 gain；`gain.ok=False` 本身不阻断后续接触重规划，计算异常才在该段退出。候选未改这段。不能把“保留该覆盖收益门限”写成“任何新视角接触前均强制 ≥3”。真实注册与接触几何资格另行控制。
2. **单次探索有候选不保证补完双侧证据。** 当前新策略允许一次值得尝试的视角，可能补完后仍不满足接触；此时原 max1 拒绝追加观察，不自动重置预算。不能用四个原端点检查通过宣称完整路径/运动/夹持已通过。
3. 新加测试是受控离线夹具，真实传感、规划路径与控制负载未由它模拟。两项缺历史夹具的跳过仍保留，不能记作全部用例执行。

## 已有回执的只读复核（未重跑）

- `one_view_tests_a02`：JUnit 642 项，其中 640 通过、2 跳过、0 失败/错误；原退出码 0；stdout 记录 `blocked_attempts=[]`，五个模块实际导入目录为本单次候选。
- `search_replay_one_view_a01`：原方法 0 个端点；候选 4 个端点，3 个可用方向中尝试 2 个，0.321501 秒。该回执不含完整运动路径或实物动作证明。

## 本次逐文件 SHA256

| 候选文件 | SHA256 |
|---|---|
| `bilateral_unresolved_observation.py` | `843abd7db26585547b48ba1d4b09f0fd5d93c00ec1c7da43cd0a8408a3c3a8b8` |
| `bilateral_unresolved_plan.py` | `cb59346e7cf72cd9e78804057523b6dc623b7282dadfa8f950ff0ee681209e73` |
| `observe_return_remote.py` | `23c3b3482fd1ca4267b1fc6089d28954589eec5f0e01b31dc8ce896af40312d8` |
| `observe_return_task.py` | `ef940cf71025de874eba20e67a6e3c5d614c50627e3f0cfe5c199f32ba58cfdc` |
| `observe_return_visual.py` | `2664f8eb9c979f73910ee1be61ca64324e5eb87c1de7987491edf8b0aaef619b` |
| `test_bilateral_unresolved_observation.py` | `ce6b4604f4cc28e0122bf60038fa18112279aa4b3777dc8d2a191cb216ebbb72` |
| `test_unresolved_integration.py` | `34f7ec6d7e1829ac1f678b1c2813e1dbdc32b76d1b5047759207a01e35a66889` |

七文件绝对路径、旧候选和正式源 SHA256、实际差异、保留函数指纹、原回执来源哈希全部在 `one_view_candidate_review.json`。

结论停在隔离候选审核阶段：无需提高现有单次上限来适配修复；后续仍需审核是否部署，并以真实的新观测与原接触/路径/执行判据验证效果。
