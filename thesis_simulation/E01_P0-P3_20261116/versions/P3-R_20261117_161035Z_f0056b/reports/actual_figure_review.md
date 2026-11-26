# P3-R 实际图表只读复核

结论：图表及重建证据的字节完整性通过；保留物理/视觉范围限制及外层退出异常。本次未生成、重跑或修改任何图表。

- 当前10图的20个PNG/PDF逐项SHA与新figure_manifest一致。
- 重建报告PASS/20；报告所绑定的figure_manifest、engine和validator SHA均与当前文件一致；canonical未变。
- 旧canonical37项锚点全部保持原SHA。
- 宿主命名空间只读pgrep确认没有存活的Python validate_figure_rebuild子进程。日志已经打印PASS，但registry仍finished=false，外层143须保留为独立异常，不能补造子进程exit0，也无须为修复记账重跑工作。

实际抽图2、3、6、9均可读。图6明确NO PREDICTED MASK，无检出时没有拿GT冒充预测；右侧隐藏真值仅作离线对比。三对象各59次真实YOLO调用，共177次，全部no_detection；未调度帧仍单列。预测纯观测文件没有evaluation键，离线合并评价文件才有；完整物体位姿误差保持null，不能称已取得分割/跟踪/位姿性能成功。

图9分开展示whole-support深度有效比例与可见目标GT分母；B1明确transfer_assumption=true、calibrated_for_dynamic_scene=false，并写明不是新物体实测失效率。B0同历史条件重放保持独立，C为假设敏感性。

语义注意：长盒图2选首个S4候选帧248.646s，独立0.5秒双侧保持确认事件为249.144s，应引用额外S4_confirmed截图/sidecar作为保持验收证据。图2本身只证明阶段标签/所选图像，不能单独证明保持通过。小盒/圆柱的完全失视属于出FOV，不能称有正投影时被夹爪完全遮挡。它们图中S2/S3/S4保持NOT OBSERVED，没有补造。

未发现需要重跑图表的字节完整性问题。建议最终报告分开写数据/图表工具通过、真实动力学阶段结果、视觉无检出和外层记账异常；不升级为完整未知抓取闭环或实机成功。
