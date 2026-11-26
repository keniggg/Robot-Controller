只读结论：目前没有足够证据提出下一项生产算法放行修复。

选定问题为 case07 的补视到位后身份确认未完成。它在同一次任务的23帧上重复，不能算23次独立真机失败。原终局为 pending=unknown,remote，但到位请求的两端 accepted 回执及时；持续拒绝发生在 appearance / homography proposal 前，不能把终局超时归于网络或 lease 缓存。原23帧 histogram colour 距离均超过0.4；shape 距离未超过0.4；ORB 互配仅1至3，未满足生成H的代数最少4点。evaluate_appearance 对 proposal=None 和真正来源错绑使用同一诊断码，因此 HOMOGRAPHY_SOURCE_BINDING_MISMATCH 不足以证明来源被混用。

原23组RGB、depth、candidate mask均缺失，附近66.807031ms的已录图不属于原拒绝源。原参考mask可逐字节重建，但在线reference RGB/feature binding仍有限制。当前源码已有严格的dense/common-face路径，不能据附近样本把它标为历史问题已修。曲面适配曾被用户暂停；本报告不恢复该方向。

重复的真实提交家族 case02/06/09 已有后续共源修复或构造验证：post-validation source_snapshot、2秒同步配置、proof cache。保留这些后续版本；没有完整历史contract/guard操作数时不再重复改lease或延长期限。

建议下一步先做有限证据对照，暂不改算法接受条件：
1. 冻结同一场景、未知目标感知入口、source时钟、参数、随机种子和当前原始资格链；为每次实际处理的到位源无损保存RGB、depth、候选mask、reference feature digest、TF、反馈括界及真实callback接收/处理时刻，按相同source键提交。监测开销单独计时。只记录观察链，不新增运动放行。
2. 先重放原真实request/ACK小记录检查层级；只能称记录驱动握手组件，不是原23帧图像算法重现。原6秒捕获窗、所有来源戳及原deadline保留。缺少原线程单调时刻时声明重放映射，不伪称逐调度复原。
3. 若新冻结输入能重现None proposal，最小诊断候选仅区分“无proposal”与“已有proposal但source/digest不匹配”；返回拒绝值、门限、期限、三连续帧规则及调用次数全部不变。不能据此记完整流程修复。
4. 诊断候选有限反例：缺proposal；wrong-reference；wrong-source；非法matrix；原histogram直接通过；shape先拒绝；deadline先拒绝。分别核对acceptance布尔和异常/截止优先级，拒绝仍拒绝；保持两条真正绑定错误的现有检查。
5. 只有取得实际图像和source身份逐项重放后，才选择一种算法或交接因素做下一候选。否则保留 safe_algorithm_fix_identified=false。

准确path/SHA、23源操作数、7回执及缺失项见 evidence_summary.json。extract_evidence.py 只读固定小结果并输出stdout，不连接ROS、不读bag、不改生产/服务。此次没有执行测试或新仿真，且不改变冻结1394任务。
