# 06H 原生发布件审查

**发布结论为 BLOCKED。** 最终两份 ELF 已通过静态构建和机器指令核验。冻结 MJB 仅找到历史摘要，最终发布件的状态恢复和 85 对 FCL 尚未实测。整个研究轮次已有两次可证实的 MuJoCo 编译器内部积分。

| 最终发布件 | 编译预算 | 直接调用 `mj_step` 的机器指令 | ELF SHA-256 |
|---|---:|---:|---|
| `zero_budget_build/native_zero.so` | 0 | 0 | `b57f897231db08679ae3a5c7a4dd58ae159b6660defdce6deccd417ce5f53a62` |
| `one_shot_build/native_one.so` | 1 | 1 | `ffb5fbafa44aaa2e7140a22721111b72fbea19a29076bb1ef3e7a3100be838fc` |

两个目录各自保留四个 C++ 目标文件、编译与链接命令、ELF 头、导入导出、重定位、依赖清单及完整压缩反汇编。`build.py` 使用冻结 GCC 9、二进制 ABI、包含目录与浮点选项，检查动态依赖路径和 SHA-256 与 06G 对应。两个 ELF 均只导出 13 个 `ng_*` 符号。正预算唯一直接调用指令定位在私有 `commit`，地址和前后指令见 `one_shot_build/build_receipt.json` 的 `direct_call`。两个 ELF 均没有 `mj_loadXML`、`mj_compile`、拆分积分或动态符号解析入口。

预算 1 的公开 `ng_commit` 在私有事务互斥锁中核对已锁定的 PREPARED、父进程与通道、重新计算全部 85 对 FCL、验证发布清单、实际生产签名、独立见证保留和持久化台账。原生端在 `O_EXCL` 保留记录与目录完成 `fsync` 后再次读取单调时钟和 UTC。到期相等即拒绝。STOP 请求可先于等待互斥锁发布原子取消标志。进入权通过比较交换取得，进入后永久闭锁。每个编译预算和每个进程均有独立身份。当前没有正式生产票或独立生产见证。本轮没有调用原生 `ng_commit`。

候选的指令和状态域为第 0 行、2 ms、一次，八路参考以 `inputs/freeze.json` 为准，双指为 −24.990/+24.990 mm。350 ms 的软件截止与内核调度及进程回收是不同测量项。最终 MJB 路径的耗时本轮没有实测。

## 编译器内建积分及其处理

首次恢复返回 `MODEL_COMPILE`。06G VFS 直接登记保留大小写的 STL 文件名；冻结 XML 的 `meshdir` 为 `assets`。该版 MuJoCo 的缓冲加入函数保留传入名字，查询先查小写 basename，再查请求路径。将冻结字节登记于 XML 规定的相对路径后，两份早期 ELF 都成功装载。同一对照的首轮失败只存通用错误码，请求原始错误缓冲现已不可回取。[MuJoCo 3.2.3 VFS 源码](https://github.com/google-deepmind/mujoco/blob/3.2.3/src/user/user_vfs.cc#L126-L139)

两份成功装载 XML 的早期 ELF 分别在 PID 39550 和 39564 中运行。每个主状态均恢复全部 108 槽，FK/FCL 前后字节相同，85 对距离逐位等于冻结证据，最小净距为 0.10490000077442663 m。两个主状态都保持 0 s。随后审查依赖库发现 `mj_loadXML` 的成功编译路径在临时 `mjData` 中调用 `mj_step`。本机冻结库的 `mjCModel::TryCompile` 在 `0x2cf55f` 调用 `mj_step@plt`，在 `0x2cf568` 释放临时数据。两个成功进程各对应一次编译器隐式真实步进。完整进程没有运行时入口探针；本轮可证实的总数下界为 2。每次临时步采用原 2 ms 步长。零主状态步数和早期 ELF 导入表不足以支持全程零步声明。[MuJoCo 3.2.3 编译器源码](https://github.com/google-deepmind/mujoco/blob/3.2.3/src/user/user_model.cc#L3777-L3792)

原始回执保留于 `atomic_preflight/zero_static`、`one_shot_static`、`development_vfs_failure`。带原始 SHA-256 的早期代码和 ELF 字节另存于 `atomic_preflight/incident_xml_compiler`。应以 `atomic_preflight/qualification_receipt.json` 解释早期 `summary.json` 的步数范围。

最终 ELF 只支持 `mj_loadModel` 对已验证 MJB 反序列化。它复核原 XML 与十个 STL 的哈希、MJB 字节摘要、加载后的再序列化摘要、模型维度、回调与私有状态。06A 独立留存的 MJB 摘要为 `d552981ff54d2c32d0db776b0d26658778e6f424652b55d996681e5da097f645`。直接资产目录与已有 ROBUST 交接包中没有定位到相应二进制；查找范围写入核查回执，当前候选在恢复前会返回 `FROZEN_MJB_MISSING`。本轮没有加载最终候选，没有重编 XML 填补缺件。该候选符合静态可构建条件，首次正式积分审批仍为 BLOCKED。
