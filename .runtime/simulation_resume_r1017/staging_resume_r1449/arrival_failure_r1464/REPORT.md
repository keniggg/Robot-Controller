# r1464 到达补视站后的首拒（只读）

**补视轨迹已经实际完成；最早失败是到达后 RGB 身份验证拒绝，最终6秒源时间的资格等待超时是后果。没有执行接近/闭合。** 原消息、结果和源码均不修改。

- 同一 plan `38188bfd760b0e2e15f58931`、session `264e1f…0455e9a`、target `g1-t2/epoch2`，到达后request在 `1794626862117168648`开始requalifying，capture deadline为 `1794626868117168648`。
- 首个被审计帧source `1794626862119168648`（到达后2ms），messages.jsonl第518行于 `1794626862453168648`报告 `arrival_original_rgb_identity_not_matched`。RGB和depth完全同戳，`exact_rgbd=true`，同戳TF、反馈夹帧与当前支持平面审计已经走到appearance阶段。
- 期限内共28个不同源帧同样拒绝，最后一个source `1794626867653168648`；其后source `1794626867853168648`在预算边缘留下 `observation_measurement_deadline_exceeded`，不应把这条末帧期限错误覆盖前28帧的身份拒绝。
- identity使用bootstrap后已资格通过的reference source `1794626825919168648`。原colour distance恒 `0.5381565332053398 > 0.4`，contour `0.0745503465990831 < 0.4`，chroma `0.04133316256798115 < 0.4`。fallback的reference keypoints=0、current=3、mutual matches/inliers=0，`NO_DESCRIPTOR_PROPOSAL`。
- 外层 `HOMOGRAPHY_SOURCE_BINDING_MISMATCH` 来自原evaluate_appearance对“没有proposal”与“proposal确实绑定错误”合用同一分支；现有记录不能据此断言串帧或digest损坏。此前20项diagnostic候选只修分类，不能让这次身份验收通过。

## 实际运动角色

| actual goal | 作用 | 轨迹时长 |
|---|---|---:|
| 1 | controller reference零位移重获；日志明确 preserving controller q/SDK words | 0.3s |
| 2 | 有界actuation observation prefix，之后真实响应确认及3帧bootstrap资格通过 | 3.0s |
| 3 | 正式far-field补视轨迹，original planner=observation；实际端点/停止检查通过 | 33.624696334s |

三段的goal id、动作接收/结束源时刻与实际物理步都在 diagnosis.json。`MOVE_PREGRASP` 是复用状态标签，本例对应补视，不代表已执行抓取预抓取路径。其后的“correcting observation endpoint”调用返回 `OBSERVATION_ENDPOINT_READY`、`physical_motion_submitted=false/no_motion=true`，没有第4个动作。测量资格失败发生在真实补视运动完成之后。

## ACK、TF与时钟

unknown/remote均在requalifying请求之后2ms源时间给出 accepted=true、qualified=false、sources=[] 的ACK，不能把pending解释成请求没到。remote只有收到unknown的qualified ACK，并汇合相同源的object/mask/status才能qualify（observe_return_measurement_remote.py:420），因此这里没有证据表明它另有独立故障。

`exact_tf_consumed=false`、`measurement_evaluated=false`由 unknown_tabletop_perception.py:3059 直接按是否qualified/completed设置，不能读成未做TF查询。真正的处理顺序（:3640–3713）先做exact RGB-D、同戳TF、SDK反馈/静止审计及支持分割，之后才到appearance拒绝。

原6秒requalification数值保持，task_clock/configuration.json明确它随真实mj_step源时推进；原session deadline尚为 `1794628026293168648`。这次未显示网络/RGB-D等待超时或物理时域耗尽。延长期限本身不能补出身份正证据。

## common measured face 与可恢复证据范围

首拒appearance audit没有 `common_measured_face` 字段；observe调用会始终传measured_face_frame，因此原冻结reference的可选measured_face不可用。premotion来源建立处会带已有同源深度/transform；但 unknown_tabletop_perception.py:3455–3467 捕获 `MeasuredFaceUnavailable` 后不保存原因，无法区分平面核不足、法线不一致、owner冲突等具体原因。

reference source精确对应 frame395、sim26.334s，处在450帧depth stress窗；该帧156702像素被置缺，剩162615有效像素。arrival首帧938与后续帧故障已停，不能把ideal display图像当成算法收到的reference depth。它提示可选face不足的原因方向，但尚未证明因果关系。

原 `_mask` 将非零像素化成uint8 0/1再做SHA256。对现存rgb_refinement_failure117/118和segmentation_failure149/150中的6个uint8全幅mask逐一按该规则核对，**均不匹配** reference=`3766c005…aa3a67` 或 current=`a3d4c616…b1b363`。前两份refine输入还早于bootstrap后的reference；后两份的anchor/last是原始候选，不等于appearance最终mask。唯一保留的object_mask发布发生在撤销时，只有payload digest、bytes=null。

public/derived的frame395、938、1024保留精确source RGB-D及元数据，路径/哈希已记录；但当前没有恢复两个exact appearance masks，不能称本次身份判断已可完整离线重复。重算mask或用近邻帧替代是另一项算法实验，本次没有执行。

本次只做读取、元数据/数组哈希与本目录报告；未改生产/SV/参数，未运行算法、测试、服务或物理。
