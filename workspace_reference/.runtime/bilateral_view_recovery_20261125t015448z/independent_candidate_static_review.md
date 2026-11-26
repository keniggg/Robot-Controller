# 独立候选静态复核

本次只读审查隔离候选；未运行pytest、ROS、设备或真实动作。审查绑定下表实际源码字节，不代表部署/运动放行。

| 文件 | SHA256 |
|---|---|
| `observe_return_remote.py` | `955b24d62267a7116fff34542bec3a1843b44b08b6907e97778983e67f9c64f3` |
| `observe_return_task.py` | `ef940cf71025de874eba20e67a6e3c5d614c50627e3f0cfe5c199f32ba58cfdc` |
| `observe_return_visual.py` | `2664f8eb9c979f73910ee1be61ca64324e5eb87c1de7987491edf8b0aaef619b` |
| `bilateral_unresolved_observation.py` | `83235b8c0084f01c9d2ac85df7871105650194a9f76ae9be1b2dfc6d79e3c068` |
| `bilateral_unresolved_plan.py` | `f87ed902f37b3707e8fe7080c56b0398b2f7073517d098bfbb01a7c0fc0ae922` |

已报告且在当前候选源码闭环的三项问题：合法v1/单视角流程被新helper误拒；bootstrap真实gateway早于begin校验；后续session元数据复用首次completed=0证明。当前remote原样保留不适用配置，task在bootstrap和begin均重验，validator拒绝已有session/后续view身份。

源码层面保留原实测高度/边界、原对侧充分时的cap；新路径仅用于双侧正跨度均不超过本帧光学不确定度且至少两次原观测预算。新的object-height只是观测预测，不是新接触带或运动许可。原注册成功与至少3个真实新体素、后续supplement及物理路径检查仍必需。

注意初始trigger源戳与后续预览帧戳本来可以不同。本候选以trigger绑定重验marker，不能把preview新帧替代旧实测证据。

剩余交付要求：重新生成最终.patch并逐字节重建核对（早期patch已落后于.py）；完成原路径集成、历史正常补视不变、过期/错位/篡改/预算不足/后续session和实际注册无增益的针对性测试。测试和运动结果不由本静态复核替代。

详细字段见 `independent_candidate_static_review.json`。
