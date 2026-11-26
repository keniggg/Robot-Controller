# 历史 MJB 的身份与保管记录

历史端点是 `inputs/frozen_stop_bench.mjb`，期望 SHA-256 为 `d552981ff54d2c32d0db776b0d26658778e6f424652b55d996681e5da097f645`。原件字节数未知。06J 已逐一读取 06A 的四份 `controller_integration/static_*/result.json`，核对其父版本 SHA256SUMS 及 `compiled_mjb_sha256` 字段。四处是同一模型摘要的记录；其中三份结果文件字节也相同。逐项路径与哈希在 [historical_mjb_identity.json](historical_mjb_identity.json)。

06A 的 `native_port.py` 第 69–76 行创建大小为 `mj_sizeModel(m)` 的 uint8 内存缓冲，将模型序列化到缓冲，对其求 SHA-256，并再次与传入模型的摘要对照。这个函数的返回值是摘要。现有档案没有原始缓冲、可定位到该缓冲的可逆分片或对应落盘回执。冻结 XML、十项网格、形状二进制以及 864 字节状态分别承载模型输入、碰撞形状和仿真状态；其中任一项单独都不足以反推出旧 MJB 字节。仅凭 SHA-256 不能实际恢复原始载荷。

06H 的 Ed25519 候选签名本轮已重新验证。发布清单 SHA-256 为 `564b5b76f98c0f69cb62e6c6862a69ecc10c5e13869f3592d4d5aea2c2f2ff7a`，清单记录目标摘要，76 个签名成员中没有该 MJB，另登记有 19 个依赖摘要。签名用途为发布证据。

06I 最终检索回执已对照封存清单。195,550 个 SSD 普通文件和 8,090 个去重 ZIP/NPZ 涉及 207,423 条 ZIP 目录记录。19 处登记位置定点检查，未决读取异常 0，精确匹配 0。06J 复用该回执，本轮全 SSD 重扫次数为 0。[06I 封存回执](historical_evidence/I/mjb_recovery/final_receipt.json) · [Windows 补充范围](windows_external_search_receipt.json)

若后来收到可读字节，可用固定摘要独立复核，记录来源设备、相对路径或归档成员、提取时间、大小及副本哈希。未来基于源文件重新构建的二进制单独登记构建环境、输出身份和保管链。若碰巧得到相同摘要，可报告内容同一，并保留这次生成的来源。
