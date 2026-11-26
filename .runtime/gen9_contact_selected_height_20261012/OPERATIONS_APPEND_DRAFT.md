<!-- 暂存段落：实际安装、组合回归及部署证据由主代理确认后再追加操作文档；不得原样作为部署完成记录。 -->

### 第9轮后：保留已选高度几何，完整重验后再交给下一阶段

封口证据澄清第9轮并非所有接触候选都失败。request40的原方案 `f0f4ad2595773b3b93d68c10` 经同源支撑法向+1.7375059905585365mm提案，得到 `856d418df04c64491bb1c8cd`，在1791808341.288757通过完整pregrasp／approach／grasp预检；同一请求重建时又先检查原失败方案，再于1791808349.074856通过同一高度方案，相隔7.786099秒。第二次成功已有网关prediction cache命中，但仍执行原新反馈、场景及上下文核验；重复耗时不能全部算为成功提案的独占求解时间。

随后的真实仿真耗时7.605773秒，返回时已晚于原90秒父阶段期限约2.119435秒。其初始双侧闭合及预载证据通过；当前原配置为close／hold-only，原validator返回 `MUJOCO_LIFT_DIAGNOSTIC_ONLY` 通过，动态lift失败仅作诊断。没有修改仿真阈值、力、质量或lift策略，也没有将过期结果接回历史请求。证据为 `gen9_analysis/current_original_simulation_gate/result.json`、`height_margin_rebuild/result.json` 及 `termination_and_fk_second_view_review.json`。第9轮仍为失败，且没有实物夹持成功证据。

最小修复只在同一请求、完全相同原始plan内容、source、ticket／epoch／phase、CAD／opening／高度证据和registration policy绑定下保留已选高度的几何recipe。下一次仿真或发布重建从原family应用该位移一次，重新执行原几何、接触证据、3mm高度门及完整fresh contact precheck；不缓存严格成功结论，不累加高度。优先提案失败时，继续原方案及剩余有限提案，跳过本次已检查的同index，仍最多原方案加三个高度提案；原期限、迭代、碰撞采样、所有源／反馈／场景检查和执行门禁保持。GEN4的60秒contact执行guard在第9轮尚未进入，不能据此声称该guard已实测通过或失效。

真实ModeAware继承链测试在安装前查出模式层override缺少新参数的 `TypeError`，已最小补齐转发，原补视yield／defer条件完整保留。新增8项覆盖参数转发以及仍应defer的情形；三次真实调用依次贯穿选择、MuJoCo筛选、最终发布。后者在原版为4失败／6通过，在候选为10通过：原版需6次strict调用，候选需4次，每次构建仍有新的完整预检。受控时钟使用实录重复区间及仿真时长、另设0.1／1／2秒新预检耗时，只证明这一反例及截止门行为，不保证将来实机一定赶上期限。

隔离最终真实MRO／yield／补视交接／网关组合208项通过，独立最终组合356项通过，独立三构建10项通过；此前95项及独立238项范围重叠，不相加。依赖版本冲突、独立测试安装路径遗漏及ROS包路径误加载原版造成的环境失败分别保留；最终回归显式断言ModeAware实际加载隔离base与override两份来源。交付清单 `gen9_contact_selected_height_20261012/delivery_manifest.json` SHA256为 `c6defbc1656421dbfd1c82f9301136c53cea5a9521226fbe824adfa52008fce2`，含两个生产文件、一个旧测试修订和两个新增测试。独立评审 `verification/gen9_selected_height_independent_review.json` SHA256为 `301b8a87898a60636631f9e6a15c5b85de29a4cf4825bae987385290221a3fd9`，同时绑定交付及三构建独立评审。

<!-- ACTUAL_RESULT_PENDING: 主代理提供实际安装/全scope组合结果、来源数、release SHA、runtime deployment SHA、三compute重载及八硬件进程保持证据后在此写入；当前不得写已部署或抓取成功。 -->
