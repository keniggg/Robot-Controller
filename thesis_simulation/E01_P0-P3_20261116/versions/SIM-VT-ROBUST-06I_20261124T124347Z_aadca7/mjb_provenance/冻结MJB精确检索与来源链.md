# 冻结 MJB 精确检索与来源链

本轮在指定范围内找到 **0** 份匹配原件。恢复需要历史文件 inputs/frozen_stop_bench.mjb，其 SHA-256 为 d552981ff54d2c32d0db776b0d26658778e6f424652b55d996681e5da097f645。已核验摘要未独立记录原始长度。MJB 加载和最终 ELF 原生预检缺少输入。

## 来源

06A 的 controller_integration/native_port.py 在 compiled_hash 中分配 uint8 缓冲区，调用 mj_saveModel(m,None,buf)，然后对缓冲区字节取 SHA-256。四份 static_*/result.json 记录相同的 compiled_mjb_sha256。06H 资格回执指向其中一份原记录，已核对其文件哈希。本轮仅作源码阅读。这些证据能追溯摘要，无法证明缓冲区是否曾保存到磁盘，也无法确定外部副本是否存在。十项来源路径、字段和实测哈希见 evidence.json。

## 搜索分母

SSD 大论文目录下检查 14,721 个目录、195,550 个磁盘普通文件路径。按容器完整 SHA-256 去重后，8,090 个 ZIP（含 NPZ）共有 207,423 条目录记录；各支持容器合计实际读出 207,686 个普通成员。各物理及嵌套路径和重复容器映射见 mjb_recovery/zip_counts_by_source.csv。扫描支持 ZIP/NPZ、TAR、GZIP、BZIP2 和 XZ。全部普通条目读取前缀以识别已知 MJB 魔数，重点条目、容器和疑似 MJB 做完整 SHA-256。对 ZIP 的每个别名路径只计其直接成员时，共有 398,068 条记录。

| 重点父版本 | 普通磁盘文件路径数 | 首次展开在该路径下的成员记录数 |
|---|---:|---:|
| SIM-VT-ROBUST-06-PREP_20261124T033231Z_7b6315 | 153 | 253 |
| SIM-VT-ROBUST-06A_20261124T040129Z_2b6c20 | 272 | 426 |
| SIM-VT-ROBUST-06B_20261124T045009Z_1f3921 | 155 | 260 |
| SIM-VT-ROBUST-06C_20261124T051440Z_5bc589 | 219 | 410 |
| SIM-VT-ROBUST-06D_20261124T054956Z_b5ca3c | 241 | 482 |
| SIM-VT-ROBUST-06E_20261124T065303Z_32d678 | 727 | 1,167 |
| SIM-VT-ROBUST-06F_20261124T085611Z_3fe88f | 920 | 1,120 |
| SIM-VT-ROBUST-06G_20261124T103641Z_0bd430 | 1,509 | 1,698 |
| SIM-VT-ROBUST-06H_20261124T113958Z_95ce06 | 3,455 | 3,672 |

同名或同魔数条目 0。相近二进制名称 model_a.dat 与 model_d.dat 合计 9 项，对应 2 种其他 SHA-256，逐条见 binary_name_neighbors.json。额外读取工作树运行时副本的 99 个磁盘文件，并对论文项目 Git 历史 147 个对象计算了完整 SHA-256。外部定点备份、目录或索引共核查 19 处，各路径的存在性、搜索方式和匹配条目见 backup_locations.json。

- 06-PREP工作台和资源：/home/zhuyupei/ssd_data/大论文/E01_P0-P3_20261116/versions/SIM-VT-ROBUST-06-PREP_20261124T033231Z_7b6315/models/stop_bench
- 06-PREP登记的母模型：/home/zhuyupei/ssd_data/大论文/E01_P0-P3_20261116/versions/SIM-VT-M3-REAPPEAR-01_20261122T055733Z_d27877/models/frozen_scene
- 06A内存序列化和回执：/home/zhuyupei/ssd_data/大论文/E01_P0-P3_20261116/versions/SIM-VT-ROBUST-06A_20261124T040129Z_2b6c20/controller_integration
- 06H冻结输入：/home/zhuyupei/ssd_data/大论文/E01_P0-P3_20261116/versions/SIM-VT-ROBUST-06H_20261124T113958Z_95ce06/inputs
- 06H原生发布：/home/zhuyupei/ssd_data/大论文/E01_P0-P3_20261116/versions/SIM-VT-ROBUST-06H_20261124T113958Z_95ce06/release_candidate/native
- 06H冻结运行库：/home/zhuyupei/ssd_data/大论文/E01_P0-P3_20261116/versions/SIM-REUSE-01_20261119T012026Z_3b8ebc/source_snapshot/.worktrees/protocol-v3-upgrade/.runtime/mujoco-3.2.3/mujoco
- 项目外对应运行时：/home/zhuyupei/alicia_wa_full/.worktrees/protocol-v3-upgrade/.runtime/mujoco-3.2.3

## 重启与覆盖核验

暂停前留存的五个 gzip 原样保留。此次完整磁盘检索的初次嵌套读取出现 69,201 条 Python 流接口异常，均集中在 7,081 个容器。重新核对磁盘副本与嵌套容器的完整哈希后，按成员全路径和出现次数完成补读，未决异常 0。两次成员明细、异常映射和最终核验共同组成完整结果。

未挂载介质、Windows 私有备份、任意加密或自定义嵌入载荷属于证据边界。另列未展开格式后缀命中 0 条，详见 opaque_named_formats.json。本轮只读取字节，模型加载与积分均为 0。最终机器回执为 mjb_recovery/final_receipt.json。
