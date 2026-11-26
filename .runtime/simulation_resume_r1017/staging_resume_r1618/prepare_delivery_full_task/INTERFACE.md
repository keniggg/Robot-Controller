# 单次 PREPARE 交接对照启动接口（仅准备，未执行）

根代理先封 source_manifest_r1621、prepare_delivery_full_plan_r1624，再将本目录两个 helper 提升到 B 的同名文件。启动器依赖根代理提供的 `prepare_delivery_trial_support_r1624.py::prerequisite_records()`，不导入执行旧1595 helper，避免旧来源全表检查误比较已替换三文件。

master/runtime 的新字段：`prepare_delivery_candidate=true`；`selected_single_factor="prepare_delivery_candidate_only"`；`prepare_delivery_plan`、`prepare_delivery_checks`、`prepare_delivery_source_transition` 与新 prerequisite 返回值逐字一致；`observed_control_review` 为 runtime_review_r1600/results.json（已封口失败，来源1592）。其他历史 prerequisites 保留原字段。`codec_support` 字段沿既有接口指本轮的新 support helper，记录名称虽旧但不引用旧执行代码。

`baseline_review`、case.previous_review、runtime.previous_run 保留1589成功历史（来源1562）。实际母 argv 独立来自 support_diagnostic_full_r1596/criteria.json（来源1592），其 previous_task/baseline_review 必须仍指1589。两种角色不能混成同一轮。新 argv 除 output/source_manifest/GPU会话/render会话/qualification绑定路径及单个 --prepare-delivery-candidate 外，严格逐项等于实际1596；资格仍复用1523/来源1521的真实7例，47项模型绑定不含本次三份接线文件，不能宣称新执行资格。

新明确授权为 continue_r1618/authorization.json；master/runtime continuation 和 standing_user_request_reference 指它，new_explicit_user_request_received=true。历史控制闩仍保留 resume1513 和 continue1578，启动器逐次核其未暂停状态，不覆盖历史控制文件，也不制造定时截止。

root/owner/case 输出固定：launch prepare_delivery_full_r1625，link_r1626，render_task_r1627，task prepare_delivery_full_r1628，review runtime_review_r1629，performance_r1630。相应 unit 为 simulation-prepare-delivery-full-r1628.service、simulation-render-data-r1627.service、simulation-prepare-delivery-load-r1630.service。master 下保留 criteria/runtime_criteria/owner_binding/owned_registry；owner.pause_helper 由根代理另行生成并绑定。

资源预算固定 criteria 路径 prepare_delivery_budget_r1624/criteria.json，absolute_task_growth_budget_bytes=7GiB，ssd_available_floor_bytes=5.5GiB，minimum_available_before_start_bytes=12.5GiB。sampler继续原2秒采样和display_stop协议，停线=max(5.5GiB,启动可用−7GiB)。这是采样停止线，不是硬字节上限，包含无关写入；未清理数据、未改变模型/运动门限。sampler保留原mask测量行为；原baseline_sampler_has_affinity_measurement字段是旧历史口径，不可据此声称1601无mask采样。

新鲜CUDA真实注册/历史帧往返、R5注册与相同成像资格、单任务无重试、原运行时钟/1700秒宿主上限及其停机规则均沿原启动器。32项任务判据由另一个review helper保持；本文件未运行任何任务或自称通过。当前缺项：新来源/资格复用证明、候选实际测试、root plan/support/reviewer/pause封口和实际依赖就绪。它们均须根代理完成后方能启动。
