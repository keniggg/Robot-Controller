# 路径映射

所有新运行输出只在本followup的runs；实际模块路径见各worker result.json，临时/缓存见环境及python_io。旧来源只读不回退，不建立软链接。

完整源映射和旧SHA：[path_mapping.json](sources/path_mapping.json)、[额外阅读来源](sources/extra_reference_mapping.json)；实际旧/新源码SHA及diff：[矩阵](diffs/source_sha_matrix.json)、[差异](diffs/source_changes.patch)。

|源职责|旧绝对根|新绝对根|
|---|---|---|
|纯frames/证据/阶段/writer与vendor|/home/zhuyupei/alicia_wa_full/paper_innovation_validation_20261027/followups/relocation_offline_readiness_20261027T112337Z/src/passive|/home/zhuyupei/alicia_wa_full/paper_innovation_validation_20261027/followups/fixed_view_pilot_preparation_20261027T124708Z/src|
|offline_guard/syscall_audit|/home/zhuyupei/alicia_wa_full/paper_innovation_validation_20261027/followups/relocation_offline_readiness_20261027T112337Z/tools|/home/zhuyupei/alicia_wa_full/paper_innovation_validation_20261027/followups/fixed_view_pilot_preparation_20261027T124708Z/tools|
|调用点历史，仅阅读|/home/zhuyupei/alicia_wa_full/paper_innovation_validation_20261027/followups/relocation_offline_readiness_20261027T112337Z/src/passive/candidate_ws|/home/zhuyupei/alicia_wa_full/paper_innovation_validation_20261027/followups/fixed_view_pilot_preparation_20261027T124708Z/sources/callpoints|
|新运行/日志/临时/缓存|无旧输出回退|/home/zhuyupei/alicia_wa_full/paper_innovation_validation_20261027/followups/fixed_view_pilot_preparation_20261027T124708Z/runs|

check-only默认只读本config文件并打印stdout；--output只有当前runs内新的无别名路径可写。sealed后继续检查使用默认stdout，不在此处追加结果。旧源码/README的命令不可执行。未来新研究副本需要重新显式映射，不能改本封口资料。
