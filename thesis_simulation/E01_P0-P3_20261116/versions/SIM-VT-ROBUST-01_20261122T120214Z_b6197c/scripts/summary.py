"""Produce the Chinese assessment from the native endpoint and path receipts."""
import numpy as np
from recover import D,dump,jsonread
C=D/'collision_analysis';K='SMALL_CORRECTION'
def main():
    old=C/'path_robust_original_r2';chosen=C/'path_robust_SMALL_CORRECTION'
    new=jsonread(chosen/'summary.json');oldr=jsonread(old/'summary.json')
    endpoint_ids=['ORIGINAL_A','STRICT_LOCAL',K,'MAX_MARGIN']
    es={n:jsonread(C/'endpoint_runs'/n/'endpoint_summary.json') for n in endpoint_ids}
    vis=jsonread(D/'candidate_poses/shortlist.json');cases=[vis['original_A'],*vis['candidates']]
    ev=jsonread(D/'results/empirical_path_decision.json')
    raw=new['results']['corners']['fcl_collision_witness'];inner=new['results']['joint_box']['fcl_collision_witness'];one=new['results']['single'];bottle=jsonread(C/'path_section_SMALL_CORRECTION/empirical_section.json')
    support=next(x for x in jsonread(C/'path_mujoco_witnesses.json')['cases'] if x['group']=='corners' and x['path']==K)
    orig=oldr['results']['empirical']['fcl_collision_witness']
    report=['# SIM-VT-ROBUST-01　固定观察终点与全路径碰撞几何', '',
      '**终点鲁棒几何通过，整条 VIA_PITCH 继续 BLOCKED。** 最终保留 SMALL_CORRECTION。它在原 carton、工作台、实测相机安装和双指参考下，使原生 FCL 在整个有符号六轴误差盒上获得正净距。由 A 转向 B 时，同一盒中仍有 Link8 与 carton 碰撞的静态构型。', '',
      '## 原 A 与新终点', '',
      '|终点|名义入画率|名义世界净距 mm|历史同步误差最小 mm|历史同步误差碰撞数|连续盒世界净距结论|','|---|---:|---:|---:|---:|---|']
    for n,r in zip(endpoint_ids,cases):
        s=es[n];c=s['category'];b=s['box']
        result='保证 ≥ %.6f mm'%(1000*b['minimum_proven_world_lower_m']) if b['positive_cover'] else '有盒内碰撞反例'
        report.append('|%s|%.3f%%|%.3f|%.3f|%s / 22,835|%s|'%(n,r['optics']['fov_ratio']*100,1000*c['nominal']['minima']['world']['distance_m'],1000*c['historical']['minima']['world']['distance_m'],format(c['historical']['collision'],','),result))
    report+=['',
      '正值为真实冻结场景的 FCL 分离距离。负值为 FCL 对相应状态已返回接触点的最大深度取负。原 A 的 22,553 个碰撞状态均涉及工作台与 Link8，其中 4,874 个还涉及 Link7。上一轮实际积分在抵达 A 前因 Link8 碰 carton 停止；本表的工作台碰撞是在终点静态施加误差后检测到的。', '',
      '40,000 个冻结关节样本中，4,521 个通过放宽观察方向后的几何筛查，其中 164 个也满足原 A 严格匹配条件。三项新终点进入完整场景 FCL。严格邻近者的 12 个逐轴极值均通过，但联合历史误差仍使 5,760 个状态发生碰撞。原 A 的 Link8–工作台净距对 J2 和 J3 的局部斜率为 +398.37 和 +216.67 mm/rad；Link8–carton 的最大局部斜率则来自 J3。详情见[终点与逐轴敏感度](终点碰撞与敏感度.md)。', '',
      'SMALL_CORRECTION 最大单轴改动 0.013323 rad。工作距离增加 7.237 mm，目标系视向改变 2.675°。完整投影面积保留原 A 的 86.57%。全历史误差下只从底边裁切，入画率为 22.498%–23.855%。联合盒角点中有 8/64 个超出原 24% 上限，整个盒仍可证明有目标体积位于相机视锥内。最大净距构型的工作距离达 249.137 mm，完整投影面积仅保留 26.79%。按保持原观察任务的优先级，选取小幅修正构型。[观察条件对照](鲁棒终点与观察任务.md)', '',
      '## 完整路径的判定','',
      '原 VIA_PITCH 共 %s 行；与冻结构型相配的新路径经原生求解和重定时后为 %s 行，采样间隔均为 2 ms。起点、经俯仰过渡点到 A、保持 A、转向 B 及保持 B 都进入静态全场预检。原路径可用实际同一历史向量构造碰撞，示例在第 %s 行，以历史正式步 %s 的向量产生 Link8–工作台接触。'%(format(oldr['reference_rows'],','),format(new['reference_rows'],','),format(orig['reference_index'],','),format(orig['error_id'],',')), '',
      '|新路径的误差口径|全路径结论|','|---|---|',
      '|名义参考|36,758 行全部检查，无碰撞；最小采样净距 +7.181650 mm，位于 move_B 的第 33,993 行。|',
      '|12 个逐轴极值|覆盖连续路径，世界净距保守下界 +%.6f mm。|'%(one['minimum_bound_by_field_m'][0]*1000),
      '|22,835 个实际同步向量|'+ev['report_zh']+'|',
      '|非对称联合盒|有角点反例，也有盒内部反例，整路 BLOCKED。|','',
      '联合盒角点反例位于计划时间 **%.3f s**（索引 %s），原生 FCL 报告 **Link8–carton 穿透 %.6f mm**。在 %.3f s 另有盒内部中心的反例，穿透 %.6f mm。两者均在关节限位内，冻结原始允许碰撞矩阵也未豁免此对。原模型的零步进静态前向计算独立检出了相同碰撞对象。以上数值属于拟议路径的静态几何。'%(raw['elapsed_s'],format(raw['reference_index'],','),raw['contacts'][0][2]*1000,inner['elapsed_s'],inner['contacts'][0][2]*1000), '',
      '在 %.3f s（索引 %s）额外把每一个历史同步向量逐一送入 FCL，该截面的最小世界净距为 +%.6f mm。全路径涵盖 %s 个“参考时刻 × 同步历史向量”组合，采用实际查询和带时域、误差域位移界的分组覆盖，并保存直接查询与保守界的不同来源。可回查[全路径报告](全路径鲁棒性分析.md)及[逐点证据](../collision_analysis/path_per_point_SMALL_CORRECTION_final.csv.gz)。'%(bottle['time_s'],format(bottle['ref_index'],','),bottle['min_world_m']*1000,format(new['reference_rows']*22835,',')), '',
      '## 证据适用范围与停止决定','',
      '一条中止的物理记录提供全部历史误差。没有该新路径的实际跟踪反馈、实际制动距离或新观察图像。误差集合不能解释为未来试次的统计分布。未降低要求、未修改原碰撞守卫；只在研究副本增加了只读场景查询与证据计算。冻结路径若要再次申请正式运行，需先解决 move_B 的盒内碰撞并另行审查动态跟踪及停止能力。[误差预算及其条件](全路径跟踪误差的充分条件.md)', '',
      '新增 MuJoCo 积分、物理试次、运动执行、执行器目标写入、RGB-D 曝光、YOLO 前向、渲染、触觉采集、训练和硬件连接均为 **0**。正式 M0–M6 保持 **HOLD**。',
      '', '[图表清单](图表清单.md) · [复算与 Windows 交接说明](复算与Windows交接说明.md) · [证据总清单](../SHA256SUMS)']
    (D/'reports/SIM-VT-ROBUST-01_中文总报告.md').write_text('\n'.join(report)+'\n',encoding='utf-8')
if __name__=='__main__':main()
