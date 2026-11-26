"""Build human-readable P0–P2 reports and separately bound drift windows."""
from pathlib import Path
import csv
import json

import numpy as np

from history_analysis import RAW, ARM, FINGER, VERSION, readrows, table, jfile, extra, verify, SOURCE_SEALS

REPORT = VERSION/'reports'


def md_table(headers, rows):
    return '\n'.join(['| '+' | '.join(headers)+' |','| '+' | '.join(['---']*len(headers))+' |']+['| '+' | '.join(map(str,row))+' |' for row in rows])


def report_history(index,s):
    schema=json.loads((RAW/'OBSPOSE03.json').read_text())['field_map']
    table(RAW/'unified_schema.csv',[dict(field=k,location_or_processing=v) for k,v in schema.items()])
    lines=[]
    for r in index:
        tag=r['series']
        family='G' if tag.startswith('G') else ('SHARED' if tag in ('M3_ONLINE','CONTACT_COOBS','CONTROL_HANDOFF') else tag.replace('_SETTLE',''))
        lines.append([tag,family,r['n'],r['recorded_ref_index_rows'],r['condition']])
    tbl=md_table(['归档流','源组短名','历史积分行','有路径索引的行','条件或终态'],lines)
    text=f"""# 历史动态数据完整性与物理谱系

{len(index)} 条归档流共 {s['archived_integrated_rows']:,} 条既有积分反馈。11 条正式或组件试次记录 {s['formal_rows']:,} 行，3 段预备沉降各 128 行。4 个 carton 来源组中 3 个有单独命名的新初始化，另 1 个复用 SETTLE-03。五个 G 工况共享同一 r27 初态，计作另 1 个来源组。方法 B 的实际运动样本为 0。

{tbl}

模型、原试次、初始化 ID、每条流的 SHA-256、父试次目录、步号与时钟范围见 [逐流索引](../raw_index/trajectory_index.csv)；[逐字段覆盖](../raw_index/field_coverage.csv) 同时保留数值缺失分母。[输入核验](../raw_index/source_verification.csv) 覆盖 {s['verified_parent_files']} 个历史文件，包括逐步轨迹来源与父清单身份。新抽样统计都使用父协议的同一步实测 q 减同一步实际写入的 CTRL。零步复位行单列；导数使用该流内的真实仿真时钟。所有记录可回查各组 NPZ 与同名 JSON。[统一字段表](../raw_index/unified_schema.csv)

CONTACT_COOBS 与 M3_ONLINE 有不同的运行标识和产生记录的单调墙钟，但 {s['same_feedback_series']['n']:,} 行的 q、qvel、CTRL、执行器力、同步误差、接触力、物理步号与仿真时间逐值相同。两次试次分开留账；描述性极值可同时引用，汇总分位数仅按试次报告。3 段沉降归各自源组，重复物体与确定性初态限制跨条件推断。[逐字段相等性](../raw_index/history_summary.json)

伺服控制输出列是八路原始位置参考，执行器力列是物理引擎反馈。指尖接触力取指定目标与 Link7/8 各活动接触记录中正法向力之和。八轴位置和速度完整；参考索引未发布时保留 −1。全场几何净距在上述逐步 NPZ 均为缺失值；发生接触时记录的带符号距离仅对应已经出现的接触对。涉及八轴 STOP 的请求、接收、参考冻结和静止确认按历史回执的作用域解释。没有接收回执的步骤不能补造墙钟。工作台支持力、关节总伺服力矩与重力项应分列。

TRACK-DIAG 是 OBSPOSE03 的同源派生。去掉其零步初态后，22,835 行的八轴误差、实测位置、速度、CTRL、步号均与本次抽取逐值一致。ROBUST-03 和 ROBUST-04A 是零运动专项核查，各增加 0 条物理轨迹。出画与重新入画按 REAPPEAR 的实际曝光阶段回查，S2 完全出画 110 次曝光，S3 恢复锚点前 34 次，S4 两次新锚点；这几项均归同一物理试次，不能给未经曝光的步附加视觉标签。[派生来源](../raw_index/extra_derived_sources.csv) · [逐阶段曝光数](../raw_index/reappearance_exposure_phases.csv)
"""
    (REPORT/'P0_历史动态数据完整性.md').write_text(text)


def arm_report():
    stats=readrows(ARM/'joint_phase_stats.csv')
    subset=[r for r in stats if r['series']=='OBSPOSE03' and r['phase']=='ALL' and r['metric']=='e8']
    fields=['signed_min','signed_max','max_abs','rms','abs_p95','abs_p99']
    fmt=lambda x:f'{float(x)*1000:.5f}'
    tbl=md_table(['轴','最小','最大','最大绝对','RMS','绝对 P95','绝对 P99'],[[r['joint']]+[fmt(r[k]) for k in fields] for r in subset])
    outside=readrows(ARM/'original_box_exceedance.csv')
    boxes=json.loads((ARM/'empirical_boxes.json').read_text())
    cb=boxes['carton_formal']
    other=md_table(['参考域','超出 OBSPOSE03 六轴盒的历史步','积分步'],[[s['series'],s['any_axis_outside_registered_box'],s['rows']] for s in outside if s['series'] in ('CONTACT_COOBS','M3_INDEP','M3_REAPPEAR','OBSPOSE03','CONTROL_HANDOFF')])
    report=f"""# 六轴动态跟踪误差

**原 OBSPOSE03 的 22,835 行只能描述这一条失败轨迹。** 其停机末态 Joint2 的有符号误差为 −12.95870 mrad。在 4 个 carton 正式或保持源组中，Joint2 的有符号范围扩至 {fmt(cb['signed_min'][1])}～{fmt(cb['signed_max'][1])} mrad；Joint5 达 {fmt(cb['signed_min'][4])}～{fmt(cb['signed_max'][4])} mrad。此范围为跨已有模拟条件的分量极值，角点不具有同步观测身份。

下表仅列 OBSPOSE03 一个源组，单位 mrad。符号与数据一致，某轴全程都为负时，有符号最大值也为负。绝对 P95/P99 是相邻仿真步的经验分位数，取样密度和所经阶段决定其权重。

{tbl}

{other}

原六轴联合盒逐端点同 ROBUST-02 的冻结证书核对。其他轨迹出现盒外姿态误差说明原分量范围不能包络这些已发生的误差。碰撞与否还取决于参考姿态、双指状态和完整碰撞几何，需查 P3 净距重放。[带源步号的各轴极值及同一时刻八轴向量](../tracking_error/witnesses.csv) · [逐轴超域计数](../tracking_error/original_box_exceedance.csv)

实际速度取原同一步 qvel，参考速度取相邻下发 CTRL 的后向差分。实际与参考加速度分别取上述速度的后向差分，时间单位沿用 2 ms 仿真时钟。缺少前样本时保留缺失值；参考切换产生有限差分尖峰，不能当作驱动器原生加速度命令。各试次、各阶段的六轴位置、速度和加速度误差均给出有符号范围、绝对峰值、RMS、绝对 P95、绝对 P99 和有效行数。[全表](../tracking_error/joint_phase_stats.csv)

OBSPOSE03 全轨迹上，Joint3 的参考速度与有符号位置误差相关系数为 −0.997，参考加速度为 +0.080；M3_INDEP 相应为 −0.999、+0.030。Joint2 的速度关联在这两条轨迹分别为 +0.400 和 −0.311。分阶段相关和按参考速率经验分位分箱均已登记，恒定分量留空。参考速度、姿态和负载在同一次动作中一起变化，相关系数不能外推为速度调节后的误差变化。[分阶段关联](../tracking_error/rate_associations.csv) · [速率分箱](../tracking_error/rate_bins.csv)

OBSPOSE03 原模型力矩分解给出 918 个样本状态，其中 1 个是复位行；其余 917 个积分步、六轴的同刻误差与本次数据逐值相等。Joint2 重力项从 0.42234 到 1.38839 N·m，与有符号位置误差的相关系数为 −0.932。停机时重力对应的静态位置误差项为 −15.427 mrad，实际误差 −12.959 mrad，同时有速度阻尼和惯性、约束项。Joint1 的重力项恒零，相关系数留空。其他物理源组只有总执行器力矩，当前没有已绑定的逐样本重力分解。研究重力独立效应还需在受控姿态和参考速度下另行采样。[重力分解关联](../tracking_error/gravity_association.csv)

完整同步向量在逐流 NPZ 的 e8[:, :6]，按原 source_step 排序。每个极值点留有原向量；笛卡尔盒只取坐标边界。[原证书域](../tracking_error/predecessor_box_binding.json) · [分工况经验盒](../tracking_error/empirical_boxes.json) · [典型时序数值](../tracking_error/time_series_for_figures.csv) · [包含请求前后逐步数据的切窗](../tracking_error/stop_window_index.csv)。发生意外接触后 OBSPOSE03 记录立即结束，停机后轨迹为缺项。
"""
    (REPORT/'P1_六轴动态跟踪误差.md').write_text(report)


def finger_report(index):
    rows=[]; count=0
    for r in index:
        tag=r['series']; m=json.loads((RAW/(tag+'.json')).read_text())
        ev={v['event']:v['source_step'] for v in m['events']}
        st=ev.get('physical_stop_confirmed')
        end=ev.get('hold_window_ended',ev.get('stopped_observation_terminal'))
        with np.load(RAW/(tag+'.npz')) as f:
            k=f['source_step'];q=f['q_actual'][:,6:]; ctrl=f['ctrl'][:,6:]
            if st is None or end is None:
                rows.append(dict(series=tag,physical_groups=1,status='T4/T5 not recorded',T4_source_step=st,T5_source_step=end,n=0,sim_window_s=None,left_max_abs_from_T4_m=None,right_max_abs_from_T4_m=None,opening_coordinate_max_abs_from_T4_m=None,constant_reference_in_window=None))
                continue
            use=(k>=st)&(k<=end)
            delta=q[use]-q[use][0];constant=bool(np.all(ctrl[use]==ctrl[use][0]));count+=1
            rows.append(dict(series=tag,physical_groups=1,status='archived gripper quiet window',T4_source_step=st,T5_source_step=end,n=int(use.sum()),sim_window_s=float((end-st)*.002),left_max_abs_from_T4_m=float(abs(delta[:,0]).max()),right_max_abs_from_T4_m=float(abs(delta[:,1]).max()),opening_coordinate_max_abs_from_T4_m=float(abs(delta[:,1]-delta[:,0]).max()),constant_reference_in_window=constant))
    table(FINGER/'confirmed_stop_drift.csv',rows)
    before=extra('SIM-VT-ROBUST-04A','certificate_binding/old_source_finger_counts.csv','predecessor conditional finger box counts')
    p=extra('SIM-VT-ROBUST-04A','finger_comparison/sensitivity_conditional_bounds.csv','predecessor small-displacement bound')
    jfile(FINGER/'conditional_source_lineage.json',SOURCE_SEALS)
    rows_by_name={r['series']:r for r in rows}
    g=rows_by_name['G1'];m=rows_by_name['M3_INDEP']
    phase=readrows(FINGER/'finger_phase_stats.csv')
    items=[]
    for tag in ['OBSPOSE03','CONTACT_COOBS','M3_INDEP','M3_REAPPEAR','CONTROL_HANDOFF','G0','G1','G2','G3','G4']:
        vals={v['metric']:v for v in phase if v['series']==tag and v['phase']=='ALL'}
        items.append([tag]+[f"{1000*float(vals[key][metric]):.6f}" for key,metric in [('left_error','signed_min'),('left_error','signed_max'),('right_error','signed_min'),('right_error','signed_max'),('common','max_abs'),('half_difference','max_abs')]])
    tbl=md_table(['试次','左误差下界','左误差上界','右误差下界','右误差上界','共模绝对峰值','差模绝对峰值'],items)
    report=f"""# 双指动态误差与保持漂移

每一行取同一步原生实际滑轴位置减已写入该滑轴的 CTRL。左、右原符号保留。共模定义为 (eL+eR)/2，差模为 (eR−eL)/2；由此得到的关节坐标开口误差为 eR−eL。该开口量没有减去夹垫表面厚度。固定参考时，仍逐步检查两个实际滑轴的位置和速度。

下表单位 mm。每行来自 1 个物理谱系；G0–G4 共用一个 r27 初态，CONTACT_COOBS 与 M3_ONLINE 的反馈逐位一致，后者在逐流统计中保留。

{tbl}

初始亚微米偏移不足以代表接下来的误差。OBSPOSE03 中两指最大绝对误差约 1.802、1.803 µm，共模占主导，半差分仅 0.00479 µm。出现闭指与目标接触的 M3_INDEP 中，半差分最大 0.313495 mm，共模最大 0.002846 mm。封存的旧 22,835 步里，有 {readrows(before)[-1]['outside_source_box']} 步至少有一指超出 ROBUST-04A 的源初态小偏移域。固定名义双指的 2.706169 mm 连续下界以及限定偏移的约 2.705716 mm 下界都有各自的适用条件。[旧域来源](../finger_error/conditional_source_lineage.json) · [完整逐流统计](../finger_error/finger_phase_stats.csv)

CONTACT_COOBS 的 post_stop_observe 段 CTRL 保持不变，从该段第一行到其余行，实测两指坐标差最多再变化 0.459324 mm。这段包含速度衰减。按原物理停止确认 T4 重新起算，G1 之后 1.000 s 内两指坐标差最大漂移 {g['opening_coordinate_max_abs_from_T4_m']*1e6:.4f} µm，M3_INDEP 之后 0.500 s 为 {m['opening_coordinate_max_abs_from_T4_m']*1e6:.4f} µm。共 {count} 个有确认窗口的运行条目；共享初始化与同轨迹的关系沿用 P0。其他条目留空。[运动、保持各段](../finger_error/phase_drift.csv) · [确认后漂移](../finger_error/confirmed_stop_drift.csv)

M3_INDEP 的右指有 425 个正法向力采样，最高 0.01574 N；正力段右指平均绝对位置误差 20.09 µm，零力段 3.70 µm。左指该试次没有正力样本。r27 G0 两侧分别有 3,303、3,306 个正力样本，正力下平均绝对误差约 0.671 mm。闭合、接触和保持条件不同，同源相关采样不能提供力引起误差的独立效应。所有力均来自原 MuJoCo 接触反馈，r27 案例属于另一对象。[逐段力关联](../finger_error/contact_force_associations.csv) · [双指速度与误差相关性](../finger_error/coordination.csv)

[finger_error](../finger_error/) 中 14 份逐时刻 NPZ 保留源组、试次、采样步、两套时钟、原坐标、参考、同步速度、共差模式和对应法向力。P3 将这类误差映射到方法 B 时，只构成离线几何扰动。当前仍缺方法 B 的双指实际运动误差和八轴实际制动区间。
"""
    (REPORT/'P2_双指动态误差与保持漂移.md').write_text(report)


if __name__=='__main__':
    index=readrows(RAW/'trajectory_index.csv')
    report_history(index,json.loads((RAW/'history_summary.json').read_text()))
    arm_report()
    finger_report(index)
