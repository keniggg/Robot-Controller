# 冻结 MJB 查找回执

**BLOCKED。** 缺失的发布相对路径为 `inputs/frozen_stop_bench.mjb`，原生源码以 `generated_pins.hpp` 的 bundle_root 为基准。候选清单 `release_candidate/RELEASE_CANDIDATE_MANIFEST.json#model_import`（清单 SHA-256 564b5b76f98c0f69cb62e6c6862a69ecc10c5e13869f3592d4d5aea2c2f2ff7a）记录所需格式和预期 SHA-256 `d552981ff54d2c32d0db776b0d26658778e6f424652b55d996681e5da097f645`。该文件不存在于 76 个已签候选成员。

定点扫描 21 个具名交接及嵌套归档，其中实读 9,653 个文件成员，逐成员以 SHA-256 比对。06A 完整及小交接包皆含 `controller_integration/static_uy14kcao/result.json`，摘要均为 `c66bdd461b39a5a85957169b4d5224564c96ae2fc012979060648a1a991e917f`，其中记载同一 MJB 摘要。全查找范围没有命中该摘要，相关 C 盘和交接目录亦无同名候选。只在限定目录及指定父版本中作此判断。

可从 06-PREP 或 06F 父包复核模型 XML、10 个 STL、scene_contract.json 与 shapes.bin，另外从 06F 找到准确的 MuJoCo 和 libm 二进制。资源摘要及各归档路径见 frozen_resource_matches.json、mjb_search_receipt.json。可读的这些文件只支持来源追溯。精确 MJB 尚未找回，未进行重建或替换。

最终两 ELF 的原生预检保持 NOT_RUN。之前 108 槽、85 对 FCL、零时间及浮点记录只绑定两份早期 XML ELF。对最终 MJB 路径只能核到源码契约，包括 MJB 摘要、再序列化校验、维度、同一主 MjData、参考第0行、双指 −24.990 / +24.990 mm 和 0 s。