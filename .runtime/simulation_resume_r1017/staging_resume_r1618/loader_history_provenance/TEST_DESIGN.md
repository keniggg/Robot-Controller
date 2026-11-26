# 推荐定向验证（尚未执行）

仅在根代理安排的独立临时目录与隔离runner中验证纯审计代码，不重跑MuJoCo、ROS、GPU或历史loader测试。先记录旧summary、manifest和审计文件SHA，结束后逐项核对原件不变。历史检查的执行次数和物理步数均不得增加。

1. 当前文件字节等于自身历史manifest时，返回archived=false、原路径、原SHA。
2. 当前1621 `a_physics_run.py` 已变为fa9339…，历史1403/1592预期380eb1…；显式before档案380eb1…应通过，返回原import路径与不同的真实archive路径，historical_test_reexecuted=false。
3. 当前原路径已不存在但同一显式档案完整时，仍可验证历史字节；不伪造current_source。
4. 独立未来场景中测试文件、runner或probe源码改变时，用历史criterion/helper逻辑ref和明确档案核验原测试字节；结果中不能把历史逻辑ref当作当前可直接读取的文件ref。
5. 只篡改import记录SHA、只篡改expected SHA，均拒绝。
6. 把recorded和expected同时改成当前新SHA，但历史manifest仍为旧SHA，必须拒绝（防SHA替换）。
7. 修改历史manifest字节但仍传原manifest ref，必须拒绝；resolver过程中修改manifest也须被末次校验拒绝。
8. 解析到字节错误、空、截断、其他版本或另一文件的档案，均拒绝。
9. 缺少对应历史manifest/path的显式档案映射，必须拒绝；不得自动尝试其他路径或当前SHA。
10. 档案路径为符号链接、非canonical路径、相对路径或等于原导入路径时，必须拒绝。
11. 档案在首次SHA检查后改变，末次checked_path必须拒绝；非FileNotFound的当前文件读取错误不能静默回退。
12. bootstrap原路径改变、escaping output/bootstrap、未知category或原隔离失败，保持拒绝。
13. 不完整import audit、少/重复/遗漏JUnit、跳过/失败、collection/run ID不一致，保持原拒绝。
14. AST对照只允许新增纯helper和修改verify_loader_checks；32个顶层check调用AST必须完全一致。
15. 本轮真实末态two_sided=false及缺失graph/child/import封口保持失败；历史来源核验成功不能产生full_task_success或实时性能通过结论。

接口假设：reference/checked_path及显式archive resolver由冻结审核器提供。单测可提供只读临时文件实现来验证边界；真实档案定向验证须保留原执行manifest与plan的完整ref校验，不能以mock结果冒称真实资料已通过。暂不建议重复整套历史loader回归：本变更只改变审核字节留存方式，没有运行新生产代码。
