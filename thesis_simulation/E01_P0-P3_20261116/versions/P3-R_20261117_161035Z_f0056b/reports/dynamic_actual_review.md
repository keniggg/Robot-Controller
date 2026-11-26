# P3-R 动态观测链独立只读审查

run `P3R_dynamic_20261117T162413Z_bc4c25bf`，新增实际mj_step共29472。检查78项，全部通过=True，全manifest 4608文件SHA匹配。

|对象|实际步数|仿真时长|保存帧/常规视频帧|首次指接触source秒|末尾双侧保持|结论|
|---|---:|---:|---:|---:|---:|---|
|A_long_box|9824|19.648s|301/295|248.3040000004575|1.004s|DYNAMIC_S0_TO_S4_COMPLETED|
|A_small_box|9824|19.648s|297/295|None|0.000s|RECORDED_FAILURE_OR_INCOMPLETE_STAGE_CHAIN|
|A_cylinder|9824|19.648s|297/295|None|0.000s|RECORDED_FAILURE_OR_INCOMPLETE_STAGE_CHAIN|

三试次仅初始化一次，后续9824步均为真实mj_step；前9324条控制与冻结dense source逐元素相同，之后500步固定末ctrl保持，不处方qpos/qvel。源控制来自历史记录，但当前动力结果不是state恢复渲染，未要求与历史逐字节相同。

长盒S0—S4均有实际阶段/截图，末尾双侧接触连续保持1.004秒，超过预声明0.5秒组件标准。小盒/圆柱无指目标接触，S2/S3/S4未发生；固定末命令开口23.85mm，不能为了让它们通过而用真值尺寸改控制。它们是保留的失败/不完整阶段链。

每试次295个规则采样帧覆盖19.648秒动力段，实际间隔66/68ms。9段视频各295帧、15fps、19.6667秒，事件额外帧独立保存，不混入恒fps视频；源时间逐帧映射一致。不是实时性能验收。

RGB/float32米深度和GT分开。独立重算projection/visible/有效深度无差异，图内投影面积为0与正投影但全遮挡分开。下面状态计数仅为有限控制轨迹的描述，非正式E01统计。

A_long_box: {"fully_visible": 258, "partial_occlusion": 43}；无可见目标采样=0，正投影全遮挡采样=0，最大采样失视区间约0.000s。

A_small_box: {"fully_visible": 203, "partial_occlusion": 6, "out_of_fov_or_no_projection": 88}；无可见目标采样=88，正投影全遮挡采样=0，最大采样失视区间约5.780s。

A_cylinder: {"fully_visible": 207, "partial_occlusion": 8, "out_of_fov_or_no_projection": 82}；无可见目标采样=82，正投影全遮挡采样=0，最大采样失视区间约5.380s。

原模型除mesh定位与明确目标解析几何/惯量外XML一致。所有控制在原范围、状态有限、数值警告计数为0、未出现非预期机器人碰撞；碰撞/solver未放宽。数值接触力不是电子皮肤绝对测力。

本审查不替代YOLO真实预测、跟踪/位姿、退化分支及图表重建的其它验收。全部对象为解析合成几何，不认定为YOLO训练carton实例。

补充只读核验：实际runner脚本SHA与运行开始记录/manifest一致；全部RGB与global尺寸/模式、monotonic时间顺序、公开关节反馈对dense实际步号逐一匹配；理想全画布支持域明确非D405实测支持。流式SHA分片计数无遗漏。最终78项全部通过。
