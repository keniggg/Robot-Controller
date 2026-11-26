"""Write the research report from verified numerical summaries. All text fields use archived data."""
from collections import Counter
import json
from historical_margin import *
status=read(P/'static_results.json'); tail=read(P/'tail_protocol.json'); sens=read(P/'finger_native_identity.json'); bounds_audit=read(P/'original_bound_vs_native_audit.json')
segments=read(D/'segment_protocols/frozen_segment_parameters.json'); sr=rows(P/'four_segments_summary.csv'); ext=rows(P/'primary_paired_exact.csv')
m={r['segment']:r for r in sr if r['field']=='world'}
# If any non-replaced transfer rule is contradicted, reports must abstain until its domain is determined.
assert len(bounds_audit['violations'])==0, 'original transferred bound contradicted; withdraw affected bounds and review'
def f(x):return '%.4f'%float(x)
def pp(a):return '、'.join('%.3f'%float(v) for v in a)
def wr(p,t):
    p.write_text(t.rstrip()+'\n',encoding='utf-8')
lines=['# 方法 B 分段碰撞净距与历史误差复算','',
'**方法 B 动态运动准入仍为 BLOCKED。** 四段冻结参考均可在离线场景中评价。下表区分直接 FCL 读数与借用历史跟踪误差后的筛查范围。方法 B 的实际运动反馈为 0 行，实际制动期间的净距仍未知。','',
'| 阶段 | 参考时长 s | 名义栅格最小 mm | OBSPOSE03 成对查询范围内八轴最小 mm | 多流八轴最小值的筛查下/上界 mm | 直接覆盖/映射数 |',
'|---|---:|---:|---:|---:|---:|']
for a in segments:
    seg=a['segment'];r=m[seg]
    lines.append('| %s | %.3f | %s | %s | %s / %s | %s / %s |'%(seg,a['last_s']-a['first_s'],f(r['nominal_grid_min_mm']),f(r['OBSPOSE03_exact_8axis_min_mm']),f(r['all_mapped_8axis_grid_lower_mm']),f(r['all_mapped_8axis_grid_upper_mm']),r['mapped_8axis_rows_directly_queried'],r['mapped_rows']))
lines+=['','上述范围是这些离散配置最小净距的两端。上界取已直接核对的 FCL 最小值。下界在已查询节点使用其回读减 10 nm 计算预留，余下节点使用冻结几何的位移界。两者均按原平台碰撞语义解释；六字段的独立表同时报告夹爪与目标、工作台、自碰及全环境。微米级 FCL 几何偏差的实测限制见下文。','',
'## 路径、误差与可用分母','',
'冻结轨迹共 37,617 个节点、37,616 个 2 ms 时间间隔，总长 75.232 s。共享节点 31,681（A）、33,764（W）、36,950（B）在段界定义中属于相邻两段，在步数统计中只计一次。首段包含既有起点保持、衔接、via、抵达 A 和 A 保持。全路径 SHA-256 为 `'+segments[0]['sha256_full_file']+'`。',
'',
'14 条归档流对应 5 个有记录的物理源组标识（4 个 carton，1 个 r27 共享检查点组）。逐步读取六个关节的有符号误差及两根指的独立有符号误差，坐标单位为弧度、米。以下三种放置规则均不改变历史顺序和八轴同步性。',
'',
'- `source_clock` 将历史本地步号对应至完整方法 B 相同步号，档案结束后不外推。',
'- `restart` 将每段前部配对到该流从第 1 步起的前缀，最多配至两者较短者。',
'- `align_end` 将每段末端配对到历史流的末端，保留晚期闭合与接触引起的大幅指误差作为跨任务压力条件。',
'',
'各流至少被某一段映射覆盖一次。三种放置允许出现同一个源样本的重复引用。累计 '+format(status['mapped_rows'],',')+' 个映射分布于 '+str(status['mapped_stream_segment_clock_cases'])+' 组源流/段/放置规则；它们不计为独立实验。r27 的 G0–G4 与 carton 的物体、阶段和指令不同，仅用于展示误差转移的敏感性。三条沉降短流归入各自建模来源。CONTACT_COOBS 与 M3_ONLINE 共源，不能作为独立重复。映射中只转移 e8，不转移历史世界、carton 位姿或接触标签。源起点无同步步进时使用冻结几何和前驱已核验的初态，不凭空生成一步误差。','',
'## 四类静态证据','',
'1. 名义逐点 FCL 由原有相同前段及末段 32,348 个节点，与注册批次中补齐的 5,269 个过渡节点组成。两个来源的 q8 与方法 B 逐值一致，查询场景由模型、ACM、原场景所有者和来源哈希绑定。',
'2. OBSPOSE03 每段从历史首步开始，'+format(status['primary_exact_pairs'],',')+' 个参考/历史步组合均直接进行了“仅六轴”和“六轴加双指”查询。首段只到第 22,835 个参考步，尚余 8,846 个参考步没有该源同步误差；后面三段的段首切窗覆盖全部步长。这些查询的输入来自误差转移。',
'3. 其他映射先按冻结的完整六轴盒与名义 FCL 节点估计逐点位移下界，另取 '+format(status['multisource_unique_queries'],',')+' 个原生静态见证状态检查。',
'4. 以父证书的固定双指世界下界 2.706169 mm 作为追加直接几何检查的工作分界。初筛共有 '+format(status['first_nonpositive_grid_rows'],',')+' 个八轴映射下界非正。对 '+format(tail['mapped_weak_cases'],',')+' 个达到工作分界的映射及其配对变体全部使用直接 FCL，已有输入复用、相同 q8 复用，其余 '+format(tail['new_unique_rows'],',')+' 个静态 q8 在同一原生隔离器内补算。',
'',
'环境字段的六轴位移界取六个冻结转轴包络半径与绝对角度差的点积，自碰用两侧包络之和；Link7、Link8 分别再扣对应平移关节偏移，环境场及有效自碰扣两指偏移较大者（原 SRDF 处理两指之间的配对）。对每个历史 e6 同时评价名义节点及 e6 投到证书盒的两个起点，取较紧的几何下界，计入原 10 nm 数值预留。原始转移下界与新旧直接查询合计 '+format(bounds_audit['direct_mapped_variant_rows'],',')+' 个可配对的变体映射逐字段交叉检查；超过 10 nm 核验容差的场合为 0。此项有限交叉检查不标定新的数值公差或停止阈值。',
'',
'## 双指与距离读数','',
'原阶段参考双指恒为 −0.025 / +0.025 m。实际历史指位分别保留，算法仅构造静态反事实查询。第 32,036 行（A→W）同六轴姿态下，右指移动 +0.439361 μm。原生 FCL 的 Link8–carton 距离差为 +6.804344 μm，原 Link8 三角 STL 与同一有限盒体直接复算为 +0.438276 μm。在全部 '+format(status['primary_exact_pairs'],',')+' 组直接配对的四个指–环境距离中，有 '+str(sens['counterexample_count_fields_across_all_pairs'])+' 项超出该滑动指平移幅度加 10 nm 的核验界，均处在 A→W 的 Link8–carton。对 47 个极值记录进行三角形几何核查，单次绝对距离差最高 '+f(sens['max_abs_native_vs_triangle_um'])+' μm。该偏差涉及数值距离读数，不能解释为额外物理指移，也不能据这组极值给全场求解器指定新的误差上限。',
'',
'曾检验用邻近见证点距离直接推算其余点。在 CONTACT_COOBS 的 B_hold 末端配对中，推算值相对直接读数偏高约 1.812 μm；该外推未进入最终结果。失败脚本 `finalize_margin.py` 及 `discarded_witness_extrapolation.csv` 保留复核。最终入口为 `verify_margin.py`。',
'',
'## 原生场景与停止边界','',
'原模型、安装相机、有限工作台、carton、允许碰撞关系和双指独立读回均由前驱原生可执行文件绑定。各批隔离回执记录网络阻断、生产只读、来源未变、八轴回读对应；共 '+format(status['total_native_queries'],',')+' 次完成的静态 FCL 查询，接触或越界回执 0。旧 `native_primary` 在上次暂停后因重启失去运行实例，`native_weak_tail` 单批以退出码 143 停止。两者均没有完成回执，未计入完成分母。89,958 个弱界输入按优先级分为 9 批，覆盖索引逐个去重校验。没有生成积分、控制写入或物理运动。',
'',
'四段压力结果只覆盖已配对的离散误差状态。真实跟踪速度、加速度、连续扰动、障碍逼近、停止请求到实际制动及保持漂移还需独立证据。全程有条件的 2.706169 mm 是原六轴盒、固定名义双指证书；它不能给全部八轴动态误差或任何 STOP 制动轨迹授予运动许可。',
'',
'## 数值与复算入口','',
'- `segment_protocols/frozen_segment_parameters.json` 提供四段边界、q8 起终值、范围、冻结的 v/a/jerk、分段时序/状态哈希。',
'- `path_clearance/four_segments_summary.csv` 给出四段六类净距及最不利步号；`primary_paired_exact.csv` 给出逐段六轴/八轴直接查询差。',
'- `stepwise_transfer.npz` 和 `stepwise_refined.npz` 每条矩阵的列依次为路径行、历史本地步、仅六轴最小下界 m、八轴最小下界 m；其他字段可使用 `raw_index` e8、`nominal_all_nodes.npz`、`margin_sources.json`、`historical_margin.py` 与 `verify_margin.py` 复算。',
'- 取证脚本 `native_readback.py`、`resume_native.py`、`resolve_tail.py` 分别为原平台查询、隔离器和弱界复核。`finger_distance_crosscheck.py` 调用已封存的独立三角形算法，需使用系统配套 NumPy/SciPy（PYTHONNOUSERSITE=1）。所有调用均为离线操作。',
'- 直接查询的完整 q8、各场距离、最小配对、接触列表和隔离回执在对应 `native_*` 已完成目录中。全场最小含其他机器人连杆和自碰。读数均按冻结原生模型计算。']
wr(D/'reports/方法B分段净距报告.md','\n'.join(lines))
