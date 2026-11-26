"""Assemble the Chinese technical record from the acceptance receipts."""
import csv
import json
from pathlib import Path
ROOT=Path(__file__).resolve().parents[1]
def j(p):return json.loads((ROOT/p).read_bytes())
def main():
    decision=j('admission/decision.json')
    with (ROOT/'admission/matrix.csv').open(encoding='utf-8-sig') as f: matrix=list(csv.DictReader(f))
    p=j('mjb_recovery/resumed/scan_receipt.json');c=p['counters']
    e=j('final_elf_preflight/file_identity.json')
    head="""# SIM-VT-ROBUST-06I 技术验收

**首次 2 ms 准入为 BLOCKED，有效积分预算为 0。** 指定哈希的历史 MJB 未在已查范围内找到。两个最终候选均停在模型加载之前，当前没有可签发的首步申请。

## 冻结模型的来源与检索结论

所需文件为 `inputs/frozen_stop_bench.mjb`，SHA-256 为 `{hash}`。06A 的 `SimulationSink` 将模型序列化到内存中的 uint8 数组，随后计算摘要。四份历史结果记录了相同摘要。现有记录可以确定所需字节的身份，无法证明当时曾将文件落盘或后来删除。

论文 SSD 检查了 {loose:,} 个普通文件、{archives:,} 个按内容去重的 ZIP/NPZ 容器、{members:,} 条 ZIP 目录记录。检索覆盖 06-PREP 至 06H 父目录、交接包、嵌套成员和来源索引。与文件名无关的模型头筛查和重点范围的整文件 SHA-256 均有明细。初次续扫的 69,201 个异常成员经相同容器哈希的可读原件逐一补读，遗留 0 项。另有 19 个外部路径按指定名称和备份线索定点检查。搜索范围不涵盖未挂载的 Windows 存储或任意私有备份。最小补件是上述哈希的历史文件及其原件/归档成员来源。[最终检索回执](../mjb_recovery/final_receipt.json) · [来源链](../mjb_provenance/evidence.json)

## 最终候选与状态

06H 原完整包（3,448 个条目）、原小包（222 个条目）、Windows 复核包（273 个条目）分别按各自清单校验。06H 发布清单摘要为 `{release}`。签名覆盖 76 个候选成员及 19 个外部依赖摘要。[身份回执](../audit/input_identity.json)

| 最终候选 | SHA-256 | 静态直接 mj_step 调用点 | 本轮模型加载 / 原生预检 |
|---|---|---:|---|
| native_zero.so | `{zero}` | 0 | 0 / 未运行 |
| native_one.so | `{one}` | 1 | 0 / 未运行 |

两份 ELF 都导入 `mj_loadModel`。签名实现按固定目录读取且在加载前校验 MJB 摘要。正常派发入口 `driver_native.approved()` 还会无条件拒绝，原拒绝码是 `NATIVE_ADMISSION_BLOCKED_XML_COMPILER_NO_QUALIFIED_MJB`。该字符串属于冻结的 Python 准入层。最终 C++ 候选实际包含 MJB 导入；运行目录、签名、只读父版本和正式授权均须分别满足。技术核查未改变该拒绝。[正预算候选独立核查](../admission/positive_candidate_review.json)

108 个冻结 binary64 输入合计 864 字节，时间槽为 0。第 0 行双指**控制参考**为 −24.990 / +24.990 mm；同一输入中的双指 **qpos** 为 {left:.9f} / {right:+.9f} mm。全表保留各槽二进制位型。两候选各自的主状态读回、FCL 前后哈希、运行时队列、实际所有者和浮点环境都没有实测值。冻结的 85 对参考距离中，最小项为 Link1 对 fixed_base_mount_geom，{minimum:.6f} mm。当前候选碰撞数及实测净距未知。图 4、图 5 将来源值和缺测值分别标记。[逐槽输入](../final_elf_preflight/frozen_slots.csv) · [逐对参考与实测栏](../same_state_fcl/pair_reference.csv)

**历史计数更正继续有效。** 06H 两次成功 XML 编译各自对临时 MjData 做过验证积分；全进程至少两次，精确总数未知，正式主状态与试次均为零。06I 实际 mj_step 调用、积分、模型加载、XML 编译、执行器派发、方法 B 运动、正式试次、硬件连接、RGB-D 曝光、YOLO 前向、正式授权签发及消费均为零。P2 未获得任何 MJB 加载前后拦截计数样本。[历史原回执](../inputs/06H/atomic_preflight/qualification_receipt.json) · [当前零加载回执](../mjb_zero_step_load/receipt.json)

## 依赖、截止与信任链

19 项外部依赖原件在 Ubuntu 均与签名清单一致，包括 Windows 先前只能看摘要的 12 项，完整交接包保留 19 份依赖原字节。每个候选使用独立装载器进程，在受保护预初始化阶段从 `/proc/self/maps`、`dl_iterate_phdr` 及源文件检查 14 个共享库。5 个 Python 来源核对文件身份。正式 worker 启动数为 0，实际 worker 的库映射和 Python 模块来源仍待核实。装载器夹具存在一次早期对照失效，修订后的对照及原失败记录一并归档。[逐项依赖](../runtime_dependencies/dependency_matrix.csv) · [装载器回执](../runtime_dependencies/summary.json)

终端条件上界 0.03113479698499538 小于 1/32；32 个叶节点全部覆盖。归档 247 个前缀、493 个时序和 986 个在途条件已按来源复核。宿主标量浮点探针通过，最终 worker 对相同状态和浮点契约的实测仍然缺失。[数值证据](../audit/certificate_binding.json)

父子握手复用 06H 的 52 类软件用例记录。本轮仅复核软件来源与时序。持久预约、文件和目录 fsync、最终时钟检查、原生入口的证据范围见逐事件表。06H 正常软件替身从 PREPARED 至 ACK 为 {ack:.6f} ms，替身入口距 350 ms 截止还有 {slack:.3f} ms。最后一次读钟与原生调用之间存在操作系统调度窗口，普通 Linux/VM 下缺少最坏界。对真实候选的原生握手、排队开销和截止符合性均无实测。[逐事件记录](../parent_child_handshake/events.csv) · [截止回执](../final_deadline/timing.json)

发布签名可核验。部署约定的 7 个登记、见证和台账位置均未出现。39/39 项本地软件用例取得预期结果，覆盖过期、重复预约、竞争、见证失联、台账重开和未知结果闭锁。生产授权公钥仍为 UNBOUND；机外见证未部署验收。给过 GRANT 后回滚整台虚拟机的防护仍需来自来宾系统之外的独立证据。正式票据签发、消费均为零。[信任与部署报告](../trust_anchor/生产信任根与机外见证资格.md)

## 首次积分准入矩阵

| 项目 | 结论 | 可复核的范围 |
|---|---|---|
""".format(hash=decision['expected_mjb_sha256'],loose=c['loose_files'],archives=c['unique_ZIP'],members=c['zip_members'],release=decision['candidate_release_sha256'],
           zero=e['final_elf']['native_zero']['sha256'],one=e['final_elf']['native_one']['sha256'],left=e['source_qpos'][-2]*1000,right=e['source_qpos'][-1]*1000,
           minimum=e['min_reference_pair']['signed_reference_m']*1000,ack=j('inputs/06H/final_deadline/FINAL_DEADLINE_GATE.json')['parent_ack_after_prepared_ms'],
           slack=j('inputs/06H/final_deadline/FINAL_DEADLINE_GATE.json')['entry_before_deadline_ms'])
    head+=''.join('| '+r['gate']+' | '+r['status']+' | '+r['evidence_scope']+' |\n' for r in matrix)
    head+='\n各行的缺项、依据文件和哈希见[准入矩阵](../admission/matrix.csv)。[八图清单](../figures/manifest.json)逐图绑定数值源、绘图脚本、PNG 与 PDF。\n\n本轮技术资料已归档。首次积分授权保留为零，正式 M0–M6 保持 HOLD。\n'
    (ROOT/'reports/SIM-VT-ROBUST-06I_技术总报告.md').write_text(head,encoding='utf-8')
if __name__=='__main__':main()
