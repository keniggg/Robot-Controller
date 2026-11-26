"""Document native nominal readings, complete error coverage, counterexamples and residual gaps."""
import csv,gzip,json,sys
from pathlib import Path
import numpy as np
D=Path(__file__).resolve().parent;sys.path.insert(0,str(D))
from path_native_grid import ROOT,OUT,FIELDS,read,ref,save,sha
def main(labels):
    ca=ROOT/'collision_analysis';common=read(ca/'path_grid2_common/common_result.json')
    paths=[];lines=['# 全路径鲁棒性分析','',
      '从 OBSPOSE-03 封存沉降初态独立调用原 MoveIt/FCL 和 IPTP。原生规划使用该初态实测两指。每项离线路径与裕量查询保持名义双指 −0.025/+0.025 m、冻结目标位姿、原固定安装关系及碰撞矩阵。记录的六轴误差属于一条已结束的物理轨迹。','',
      '| 共同状态 | 名义全场世界净距 mm | 全部 22,835 个历史误差的直接最小 mm | 12 个实测有符号轴端点直接最小 mm | 64 个非对称角点直接最小 mm |','|---|---:|---:|---:|---:|']
    for key,title in [('source_control','初始保持控制参考'),('settled_arm','沉降实测六轴'),('B','原 B')]:
        r=common[key];lines.append('| %s | %.6f | %.6f | %.6f | %.6f |'%(title,*[r[c]['min_m'][0]*1000 for c in ('nominal','empirical','single','box_corners')]))
    lines+=['','所有共同状态均由直接查询复核同样的目标和完整自碰、环境约束，末端距离以世界对为主。完整联合盒还须覆盖角点之间的内部状态，下文单独报告。','',
      '每条完整轨迹都包括源起点保持、0.500 s 参考衔接、原俯仰中间点、到 A、保持 A、到 B 和保持 B。路径起点、所有中间点和终点分别重新取得原生规划回执。原 VIA_PITCH 与封存参考逐位核对；小幅修正路径拥有本轮独立时间序列和 SHA-256。轨迹数组保存在 plans/path_*，本轮实际积分、动作派发、曝光、硬件和推理次数均为零。','',
      '每个原始 2 ms 参考时刻的全场净距均有真实原生 FCL 数据。停留时重复使用同一精确八轴位姿的查询结果，并记录索引对应关系。每行另含全场环境、自碰及 Link7/Link8 分别到工作台和 carton 的四对距离。FCL 重叠时，负读数指返回的接触深度；正读数指分离距离。','',
      '对整个误差集，先用冻结关节链和 STL 半径给出任意表面点位移界：六个转动半径与相应角误差绝对值逐项相乘后求和。原半径按沉降实测双指计算，本轮另加两滑指绝对位置变化之和，覆盖名义开指姿态的杆长增量。环境间隙扣除一次表面位移，自碰间隙扣除两倍。记录原五次轨迹每关节速度界，并覆盖最近 2 ms 位姿两侧各 1 ms。','',
      '远离障碍的时段直接由逐点名义全场距离界定。接近物体或工作台的时段，将全部 22,835 个实际误差按关节半径加权的绝对差分成 16 组；每组中心取真实向量，逐成员计算至中心的最大半径。12 个逐轴端点及 64 个非对称角点各自是单点分组。对整个非对称连续盒沿权重最大的宽度二分为 16 个覆盖子盒，各中心到内部任一点的最远位移有解析上界。从中心 FCL 读数扣除组内位移、时间中心至该原始姿态的实际几何位移及半步项，可将每次查询复用于整组、整个连续时段。若中心已碰撞，直接保留静态反例，负下界仅说明缺少正间隙证明。不同探针数未作为独立源组或概率。','']
    name={'original_r2':'原 VIA_PITCH','SMALL_CORRECTION':'小幅修正 A','MAX_MARGIN':'最大裕量 A','STRICT_LOCAL':'严格局部 A'}
    decision={}
    for label in labels:
        r=read(ca/('path_robust_'+label)/'summary.json'); n=read(ca/('path_grid2_'+label)/'nominal_grid.json')
        witnesses=read(ca/('path_witness_'+label+'.json'));pl=read(OUT/('path_'+label)/'receipt.json'); phases=list(np.load(OUT/('path_'+label)/'offline_reference.npz',allow_pickle=False)['phase'])
        lines+=['## '+name[label],'','全路径 %d 个时刻、%d 个不同八轴构型。名义实际 FCL 世界最小 %.6f mm，行号 %d，阶段 %s。经验集合的完整组合数为 %s，直接 FCL 覆盖的轨迹时间索引和通过几何界覆盖的时刻/成员映射分别见 nominal_each_2ms.npz 与 coverage_map.npz。'%(n['rows'],n['unique_queries'],n['nominal_per_field_min_m'][0]*1000,n['nominal_per_field_argmin_index'][0],phases[n['nominal_per_field_argmin_index'][0]],format(r['complete_cartesian_finite_evaluations_accounted'],',')),'',
          '| 误差口径 | 额外直接 FCL 数 | 全路径世界下界 mm | 自碰下界 mm | 世界最弱阶段/参考步 | 直接碰撞探针数 | 判定 |','|---|---:|---:|---:|---|---:|---|']
        final_emp=None
        if label=='SMALL_CORRECTION':
            fin=ca/('path_substep_'+label);refined=ca/('path_refined_'+label);sec=ca/('path_section_'+label)
            assert read(fin/'isolation_result.json')['passed'] and read(refined/'isolation_result.json')['passed'] and read(sec/'isolation_result.json')['passed']
            final_emp=read(fin/'final_empirical.json'); section=read(sec/'empirical_section.json'); refine=read(refined/'refinement.json')
            er=r['results']['empirical']
            er.update(whole_scene_minimum_certified_positive=final_emp['empirical_complete_continuous_pass'],minimum_bound_by_field_m=final_emp['min_lower_m'],
                collision_probe_count=er['collision_probe_count']+section['collision_count']+refine['observed_collision_count']+len(final_emp['raw_proven_collision_witness']),
                direct_fcl_rows=er['direct_fcl_rows']+section['n']+refine['new_direct_fcl']+final_emp['new_substep_queries'])
            wi=witnesses['empirical']['bounds']['world'];idx=final_emp['limiting_ref'][0];wi.update(stage=str(phases[idx]),ref_index=idx,pair_at_bound_anchoring_query='Link8/diagnostic_target')
            with np.load(fin/'substep_complete_empirical.npz') as z:fl=z['lower_m']
            cin=ca/('path_per_point_'+label+'.csv.gz');final_csv=ca/('path_per_point_'+label+'_final.csv.gz')
            with gzip.open(cin,'rt') as f1,gzip.open(final_csv,'wt') as f2:
                rr=csv.DictReader(f1);ww=csv.DictWriter(f2,fieldnames=rr.fieldnames);ww.writeheader()
                for rrrow in rr:
                    ix=int(rrrow['reference_index'])
                    for col,field in enumerate(FIELDS): rrrow['empirical_'+field+'_lower_m']=fl[ix,col]
                    ww.writerow(rrrow)
        for k,cn in [('empirical','全部历史联合误差'),('single','12 个单轴有符号端点'),('corners','64 个有符号角点'),('joint_box','含内部的连续联合盒')]:
            g=r['results'][k];w=witnesses[k]['bounds']['world']; status='有碰撞反例' if g['collision_probe_count'] else '连续正裕量已证' if g['whole_scene_minimum_certified_positive'] else '下界未证正，未见直接反例'
            lines.append('| %s | %d | %.6f | %.6f | %s / %d | %d | %s |'%(cn,g['direct_fcl_rows'],g['minimum_bound_by_field_m'][0]*1000,g['minimum_bound_by_field_m'][1]*1000,w['stage'],w['ref_index'],g['collision_probe_count'],status))
            paths.append(dict(path=label,error_set=k,source_groups=1,nref=pl['rows'],duration_s=pl['last_time_s'],direct_queries=g['direct_fcl_rows'],world_lower_mm=g['minimum_bound_by_field_m'][0]*1000,self_lower_mm=g['minimum_bound_by_field_m'][1]*1000,worst_reference_index=w['ref_index'],worst_phase=w['stage'],worst_pair=w['pair_at_bound_anchoring_query'],min_joint_headroom_rad=g['minimum_joint_bounds_headroom_rad'],direct_collision_count=g['collision_probe_count'],continuous_positive=g['whole_scene_minimum_certified_positive'],conclusion=status))
        if final_emp:
            limits=final_emp['limiting_ref']
            lines+=['','实际同步误差与联合盒得到不同结论。move_B 第 34,336 行对全部 22,835 个同步向量分别作 FCL 查询，最小为 +%.6f mm，对应实际物理误差步 %d。初筛未证正的 %d 个时刻先用 %d 个额外原生中心和实测误差分组复查；尚余 %d 个时刻、%d 个单独误差与2 ms时间单元，逐个按五次曲线分成两个半区间，从中点作 %d 次 FCL 静态查询，并用解析链长位移扣除其各自剩余半区间。完整经验集合的最弱正下界为 **%.6f nm**，位于 %s 第 %d 行（%.3f s）。每个证书显式扣除 10 nm 数值预留。该正下界属于这一个历史误差集合和冻结几何计算口径；实际执行、网格与相机安装的不确定度没有纳米级精度认证。它不能支持相同逐轴边界下任意联合偏差通过，也不能签发运动许可。'%(section['min_world_m']*1000,section['argmin_recorded_local_step'],refine['initial_nonpositive_rows'],refine['new_direct_fcl'],final_emp['initial_residual_times'],final_emp['initial_residual_cells'],final_emp['new_substep_queries'],final_emp['min_lower_m'][0]*1e9,phases[limits[0]],limits[0],limits[0]*.002),
             '', '完整 %d 个时间–误差组合的最终逐时刻表为 path_per_point_SMALL_CORRECTION_final.csv.gz，初筛、细化与最终证书依次保存在 path_robust_SMALL_CORRECTION、path_refined_SMALL_CORRECTION、path_substep_SMALL_CORRECTION。'%(final_emp['whole_route_error_time_combinations'])]
        for k in ('empirical','single','corners','joint_box'):
            g=r['results'][k]
            if g['fcl_collision_witness']:
                z=g['fcl_collision_witness']; hit=z['contacts'][0];lines+=['','%s 出现静态碰撞样本。参考步 %d（%s），偏差编号 %d，原生 FCL 相交对 %s 与 %s，返回深度 %.6f mm。经验组的编号为实测轨迹步号；单轴、角点和连续盒编号仅标识构造点。'%(k,z['reference_index'],z['phase'],z['error_id'],hit[0],hit[1],hit[2]*1000)];break
        lines+=['','每个原始时刻、误差口径、四个关键碰撞对及全场下界分别保存在 path_per_point_%s.csv.gz。最弱时刻的参考六轴、查询输入、物理误差源步、碰撞对、场景身份及直接低值见 path_witness_%s.json。'% (label,label),'']
        decision[label]=dict(nominal_pass=n['all_joint_limits'] and n['native_collisions']==0,empirical_pass=r['results']['empirical']['whole_scene_minimum_certified_positive'],single_pass=r['results']['single']['whole_scene_minimum_certified_positive'],asymmetric_box_pass=r['results']['joint_box']['whole_scene_minimum_certified_positive'],any_proven_collision=any(row['collision_probe_count'] for row in r['results'].values()),plan=ref(OUT/('path_'+label)/'receipt.json'),source=ref(ca/('path_robust_'+label)/'summary.json'))
    lines+=['## 双引擎复核','','新路径的盒角反例在 move_B 第 33,952 行由原生 FCL 检出 Link8–carton 相交。冻结 MuJoCo 编译网格的静态凸体复算在该构型给出 −0.128281 mm。在联合盒内部代表构型第 34,208 行，凸体复算同样给出 −0.103523 mm。完整经验截面的最低构型复算 +0.069084 mm。检测器与机械臂、支撑和碰撞守卫均未运行新的动态试次。详细构型及静态接触字段见 path_mujoco_witnesses.json。','','## 证据范围','','单源非对称误差集合、假定各时刻误差仍在集合内的连续几何资格，以及实际运行时能否维持这些误差范围，是三个独立问题。通过的几何条目仅适用于该冻结模型、关节误差范围和桌面场景。新独立源组、真实运行误差及原守卫均需另行评价。未通过的路径保留原始反例或未证正区间，正式 M0–M6 继续 HOLD。']
    with (ROOT/'reports/全路径鲁棒性分析.md').open('x') as f:f.write('\n'.join(lines)+'\n')
    with (ca/'path_candidate_comparison.csv').open('x') as f:w=csv.DictWriter(f,fieldnames=list(paths[0]));w.writeheader();w.writerows(paths)
    save(ca/'path_selection_evidence.json',decision)
if __name__=='__main__': main(sys.argv[1:])

