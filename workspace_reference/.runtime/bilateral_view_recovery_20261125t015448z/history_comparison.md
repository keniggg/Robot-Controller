# 补视前段历史对照（只读）

结论：已有同轮证据表明旧真机流程可完成补视运动和新视角再感知。最新一轮停在补视候选生成阶段，其已有侧面实测高度约 1.7 mm，原预测规则将新侧面可用高度限制到该值，而有效增益要求为 3 mm。3 mm 门限在旧通过前段的记录中已经存在；不能把本轮失败写成全局入口失效，也不能据此直接降低门限。

## 同轮对照

| 运行 | 首个方向负/正侧高度 mm | 选中补视预测增益 mm | 实际阶段 | 最终结果 |
|---|---:|---:|---|---|
| `20261104T024601.296446Z_8d6672c5665c4ce7bc946ad909ece3b3` | 0.832/10.950 | 4.691 | 补视运动+到位3帧合格+新视角接触重规划 | 失败，见原结果 |
| `20261103T110315.516270Z_c9c83e47f15049b29f592b15535f2165` | 0.845/6.687 | 3.305 | 补视运动+到位3帧合格+新视角接触重规划 | 失败，见原结果 |
| `20261124T113348.108081Z_b5428a5cf4094775a53dd07afb376708` | 0.849/10.158 | 5.672 | 闭包bag实测补视运动，到位测量超时 | 失败，见原结果 |
| `20261124T124118.317562Z_061f2a584bee447da09385055809b3ee` | 0.617/1.742 | 无候选 | 未产生补视运动 | 失败，见原结果 |

旧两轮到位合格后进入新视角接触计划，之后在预抓取执行交接处拒绝。不是完整抓取通过。旧 `return_verified_stamp_ns=0`，不表示已经回到初始位。

## 同日真实动作证据

20261124T113348...b5428a5 的关闭 `keyframes.bag` 已直接以 rosbag 只读：
- `/alicia_controller/follow_joint_trajectory/goal` 1 条，GoalID `/motion_gateway-1-1795520052.505`，原 stamp_ns `1795520052504657506`。
- 39 个轨迹点，末点 duration 36.884539 s；result stamp_ns `1795520089420677420`，status=3、error_code=0。
- 702 个 `/alicia_d/accepted_joint_states`，J2 实测跨度 53.96484375°、J3 75.498046875°、J5 70.13671875°。
- `correcting observation endpoint` 状态原 stamp_ns `1795520090291322708`；随后测量超时 stamp_ns `1795520096481940269`。
- 仅此bag闭包只读，无ROS master连接、无设备操作。该bag本次未重算整包SHA，所读原件路径和其manifest SHA已列机器清单。

## 配置差异和结论边界

同日 gen5 的模型 SHA256 与当前相同，但手眼仍是 `current_assembly_effective78_eye_on_hand.yaml`，最新 gen10 已换手动30组手眼。这不是严格控制变量对照。当前正式源码 SHA只证明本次读取身份，不冒充历史全部加载字节证明。侧面变薄是实际冻结输入差异，尚无法在深度缺测、侧面提取、初始姿态、摆放和标定之间归因。

## 源码机制

- `observe_return_visual.py:348-367`：保留对侧样本数至少12且span>0时，把预测新侧面高度限制为 `min(object_height, opposite_span)`。
- `reachable_observation_views.py:318-322`：`required=(previous+gain_target+0.0002)/observation_span` 达到1就跳过方向，尚未进行其关节空间搜索。
- 以前成功进入补视运动的audit同样有 `effective_gain_target_m=0.003` 与 `opposite_height_limits_useful_exposure=true`。

## 原始证据索引

### 20261104T024601.296446Z_8d6672c5665c4ce7bc946ad909ece3b3
- 结果：`/home/zhuyupei/ssd_data/实验记录/Robot-Controller/grasp_records/20261104T024601.296446Z_8d6672c5665c4ce7bc946ad909ece3b3/result_summary.json`
- 调用日志：`/home/zhuyupei/ssd_data/实验记录/Robot-Controller/grasp_records/20261104T024601.296446Z_8d6672c5665c4ce7bc946ad909ece3b3/runner.log`
- audit `/home/zhuyupei/ssd_data/实验记录/Robot-Controller/grasp_records/20261104T024601.296446Z_8d6672c5665c4ce7bc946ad909ece3b3/keyframes_audits/3af8f9353fb78ef218ae8b49a8c4d88234d1e3ed91f4963d3554bfb5c29b25e7.json`：request=464、plan=e55df976e150f3505196583a、phase=observation_prefix。
- audit `/home/zhuyupei/ssd_data/实验记录/Robot-Controller/grasp_records/20261104T024601.296446Z_8d6672c5665c4ce7bc946ad909ece3b3/keyframes_audits/2534015862c00333b567a1aba13f8395872f87746a48001bac4b90d6e56ff901.json`：request=495、plan=2403f6e0135b21458cb08226、phase=observation_contact。
  同轮合格源戳：`[1793760439944291830, 1793760440217458724, 1793760440480497837]`。
### 20261103T110315.516270Z_c9c83e47f15049b29f592b15535f2165
- 结果：`/home/zhuyupei/ssd_data/实验记录/Robot-Controller/grasp_records/20261103T110315.516270Z_c9c83e47f15049b29f592b15535f2165/result_summary.json`
- 调用日志：`/home/zhuyupei/ssd_data/实验记录/Robot-Controller/grasp_records/20261103T110315.516270Z_c9c83e47f15049b29f592b15535f2165/runner.log`
- audit `/home/zhuyupei/ssd_data/实验记录/Robot-Controller/grasp_records/20261103T110315.516270Z_c9c83e47f15049b29f592b15535f2165/keyframes_audits/a5b75bc72666fa698091a81b60f64525b13cea68be5204dcde1aae95513c87ef.json`：request=2、plan=b160e4b38520b3722120059f、phase=observation_prefix。
- audit `/home/zhuyupei/ssd_data/实验记录/Robot-Controller/grasp_records/20261103T110315.516270Z_c9c83e47f15049b29f592b15535f2165/keyframes_audits/3d8d7ff90de8c1f7bb8aed56fd1e7d911cb5535f14841265cd466324945308be.json`：request=34、plan=affffc09924c4bf839a83566、phase=observation_contact。
  同轮合格源戳：`[1793703867398189544, 1793703867667737245, 1793703867932270526]`。
### 20261124T113348.108081Z_b5428a5cf4094775a53dd07afb376708
- 结果：`/home/zhuyupei/ssd_data/实验记录/Robot-Controller/grasp_records/20261124T113348.108081Z_b5428a5cf4094775a53dd07afb376708/result_summary.json`
- 调用日志：`/home/zhuyupei/ssd_data/实验记录/Robot-Controller/grasp_records/20261124T113348.108081Z_b5428a5cf4094775a53dd07afb376708/runner.log`
- audit `/home/zhuyupei/ssd_data/实验记录/Robot-Controller/grasp_records/20261124T113348.108081Z_b5428a5cf4094775a53dd07afb376708/keyframes_audits/3d5d546900cf1e8086dd56a25e154f68146a16925800f0b49459b57a6bed5ca3.json`：request=37、plan=ef8e9ce783634664815c8d6e、phase=observation_prefix。
### 20261124T124118.317562Z_061f2a584bee447da09385055809b3ee
- 结果：`/home/zhuyupei/ssd_data/实验记录/Robot-Controller/grasp_records/20261124T124118.317562Z_061f2a584bee447da09385055809b3ee/result_summary.json`
- 调用日志：`/home/zhuyupei/ssd_data/实验记录/Robot-Controller/grasp_records/20261124T124118.317562Z_061f2a584bee447da09385055809b3ee/runner.log`
- audit `/home/zhuyupei/ssd_data/实验记录/Robot-Controller/grasp_records/20261124T124118.317562Z_061f2a584bee447da09385055809b3ee/keyframes_audits/835cb8c93f01846323341887466fbd78547dd327b031b77fb91f6a1b39e4320d.json`：request=730、plan=、phase=observation_prefix。

## 已核对原件 SHA256

完整25份小文件来源清单、逐个实际读取SHA256、原始命令和详细数字在 [`history_comparison.json`](history_comparison.json)。机器JSON SHA256：`f9ca8f29306b84bf544f4174fab5988ff690f952c52efe8523f225bbfe5e98fa`。

未修改正式源码、配置或设备状态。
