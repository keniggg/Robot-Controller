# 自采A/B与抓取部署输入链审查

2026-10-26，实际VMware Ubuntu；只读来源，写入本独立SanStand目录。接续原审查，旧文件保留。

- [审查结论与完成进度](审查结论.md) / [机器可读进度](完成进度.json)
- [两条处理链对照](tables/两条处理链对照.md) / [逐段采集登记](tables/自采逐段登记.md)
- [逐项配置/历史读回/当前未知登记](tables/evidence_levels.csv)
- [旧样本可复用范围](旧样本可复用范围.md) / [缺失记录清单](缺失记录清单.md)
- [后续统一采集协议，未执行](protocol/统一采集协议.md)
- [来源原路径与SHA256](source_manifest.json) / [接续补充来源](sources/continuation_manifest.json)
- [版本比较](tables/source_versions.csv) / [现有support结果原名登记](tables/existing_support_result_registration.json)
- [命令与复现说明](命令与复现说明.md) / [独立表项复核](logs/independent_metadata_checks.json)
- [最终原件/副本/交付物字节核验](logs/final_verification.json) / [包内SHA256](SHA256SUMS)

sources保留491份原始有限副本和按SHA读回的历史manager；大原始文件仅登记原路径/大小/SHA。后续原件移动时按原路径和回溯库索引查询，不能称本包保存了全部录制。SHA证明字节完整性，不证明标定、实时部署、精确回放或抓取成功。

本轮不启动节点/设备、不切预设、不执行仓库入口或补采；新增网络、Stage2、抓取评价均0。当前运行有效配置未知，缺失记录明确列出。完成核验后停止。
