# 历史 loader 来源审计候选（仅准备）

本目录修复一个审核方法问题：历史1403 loader测试实际导入的源码，不能要求在1621以后的当前路径仍保存同一字节。历史测试仍属于原来源、原执行和原结果；档案只证明原字节的留存，不给改变后的运行代码授予新资格。

`loader_history_provenance.py` 提供独立的只读函数；`reviewer_integration.patch` 展示接入旧审核器的方法。完整 candidate 仅供静态查看，保留1624/1629旧所有权，不能直接用作新任务入口，也不要对已存在的1629输出重新运行。根代理须另行冻结未来审核发布入口及输出。

验证链为：实际历史import记录SHA = 记录expected SHA = 该次历史execution manifest SHA = 真实保留字节SHA。当前文件不符或已不存在时，仅查询现有 `revision_archive_sources` 对该历史manifest返回的显式来源计划档案；没有任意 alternate_path 或 replacement_sha 参数。来源计划本身、其前驱manifest及档案必须由既有resolver核验，新增未来来源转换仍须显式加入该resolver，不能扫描目录自动信任。

证据中保留原import路径、实际execution manifest、当时记录的SHA、目前文件ref，以及真实档案ref；档案路径不冒充当时执行路径。解析manifest使用同一次读取的SHA校验；选择档案后再次校验manifest和档案。错误、权限故障、未声明档案及SHA不符均保留失败。

最小接线仅修改 `verify_loader_checks`：覆盖历史import audit和同函数内测试文件、runner、probe及probe结果helper的来源记录；bootstrap仍要求实际旧output/bootstrap下原路径字节一致。保留原测试清单、隔离、完整import audit、逐个JUnit、失败/跳过拒绝、collection/run覆盖及probe的原判据。32个顶层check调用AST完全一致。

未执行测试、导入审核器、运行服务或物理；未写SSD、修改正式来源或改写1629失败结果。该修改不补造本轮缺失的graph/results、child_results或图进程导入封口，不修正独立ARM来源接线，也不把本轮末态不合格对夹改成通过。

## 已准备的有限回归入口（未执行）

`run_provenance_regression.py` 配合 `regression_inputs.json` 共13例：真实1404/run07 import + 1621前驱档案、当前同字节、当前路径缺失，以及SHA替换、缺/错档案、相对/符号链接档案、manifest/档案期间变动、未冻结原路径和32项check AST保持。只导入纯helper，不导入完整reviewer。

根代理须把runner、helper及inputs的精确SHA纳入独立组件来源绑定，并用既有隔离入口/新SSD输出调用runner的 `--run`；建议外部硬watchdog60秒，内部软限30秒，单进程，无硬件/网络/物理。默认不带 `--run` 仅描述，不自行启动隔离器。用例临时文件仅写本次runner输出下，原始档案逐项只读，结束复核所有输入SHA。不能把这13例当作重跑历史loader回归或完整任务通过。
