"""Join completed domains and compare discrete upper against proved continuous lower."""
import csv,sys
from pathlib import Path
import numpy as np
sys.path.insert(0,str(Path(__file__).resolve().parent))
from cert_source import *
from cert_bind import time_leaves
SETS_MAIN=('nominal','single','empirical','registered25','corners','known_interior','signed_box')
F=['world','self','Link7_table','Link7_carton','Link8_table','Link8_carton']

def summarize():
    time_leaves()
    G=np.load(OUT/'common_bounds.npz')
    source=dict(nominal='nominal_continuous',single='single',empirical='empirical',registered25='empirical',corners='corners',known_interior='joint_box',signed_box='joint_box')
    common={k:G[key].min(0) for k,key in source.items()}
    strongpath=OUT/'common_tighter/isolated/strengthened_common.npz'
    with np.load(strongpath) as x:
        assert np.array_equal(x['source_index'],G['source_index']) and np.all(x['world_self_and_pairs_m']+1e-15>=x['inherited_lower_m'])
        sg=x['world_self_and_pairs_m'].min(0)
    for k in ('signed_box','corners','known_interior','registered25','empirical'): common[k]=np.maximum(common[k],sg)
    nominal=read(R/'collision_analysis/path_grid2_SMALL_CORRECTION/nominal_grid.json')
    empir=read(R/'collision_analysis/path_substep_SMALL_CORRECTION/final_empirical.json')
    single=read(BASECERT/'single_receipt.json')
    stats=read(OUT/'station_fcl/profile_summary.json')
    plan=read(D/'candidate_paths/legs.json')['candidates']
    statrows=list(csv.DictReader((D/'collision_analysis/station_profile_final.csv').open()))
    rows=[];notes={}
    for name in 'ABC':
        notes[name]={}; use=[r for r in statrows if r['method']==name]
        first=read(OUT/('continuous_'+name)/'continuous_result.json')['categories'] if name!='C' else None
        if name!='C':
            hi=read(OUT/('precision_'+name)/'signed_box/result.json')
            iso=read(OUT/('precision_'+name)/'isolation_result.json')
            assert (iso.get('returncode',iso.get('exit_code',0))==0) and (hi['total_direct_collisions']==0 or not hi['pass_positive'])
            old=first['signed_box'];strongest=np.array(old['minimum_complete_by_field_m'])
            if hi['pass_positive']:strongest=np.maximum(strongest,np.array(hi['minimum_complete_by_field_m']))
            fr=read(D/'collision_analysis'/('precision_frontier_'+name+'.json'));assert fr['whole_domain_positive']
            strongest=np.maximum(strongest,np.array(fr['lower_m']))
            notes[name]['decision_lower_source']=ref(D/'collision_analysis'/('precision_frontier_'+name+'.json'))
            notes[name]['final_all_cells_at_target']=fr['all_cells_at_target'];notes[name]['final_cells_below_target']=fr.get('cells_below_precision_target',0)
            for r in first.values():assert r['pass_positive'] and r['unresolved_leaves']==0 and abs(min(r['audit_mass_certified_by_leg'])-1)<1e-9
            notes[name].update(initial_floor_m=old['minimum_complete_by_field_m'][0],refinement_target_m=hi['target_floor_m'],
                         precision_certified=hi['pass_positive'],precision_undecided=hi['unresolved_leaves'],
                         precision_native=hi['method_new_native'],precision_positive_leaves=hi['certified_leaves'],
                         whole_signed_box_upper_probe_m=min(float(row['lowest_world_mm']) for row in use if row['category'] in ['corners','known_interior','historical25'])*.001)
        for cat in SETS_MAIN:
            status='PASS';why='native centers plus full continuous subdivision';cert=None
            probe_category={'signed_box':'corners','empirical':'historical25','registered25':'historical25','known_interior':'known_interior','single':'single','corners':'corners','nominal':'nominal'}[cat]
            dist=[float(r['lowest_world_mm'])*.001 for r in use if r['category']==probe_category];upper=min(dist)
            if name!='C':
                cet=first[cat];cert=np.array(cet['minimum_complete_by_field_m'])
                if cat in ('signed_box','empirical','registered25','known_interior','corners'):
                    cert=np.maximum(cert,strongest)
                    why+='; signed-box containment also used for enclosed subsets'
                whole=np.minimum(common[cat],cert);leaf=cet['certified_leaves'];w=0;probe=cet['method_new_native']
            else:
                leaf=None;w=0;probe=None
                if cat=='nominal':
                    whole=np.array(nominal['nominal_continuous_lower_m']);cert=whole
                elif cat in ('empirical','registered25'):
                    whole=np.array(empir['min_lower_m']);cert=whole
                elif cat=='single':
                    whole=np.array(single['minimum_bound_by_field_m']);cert=np.array(single['phase_result']['move_B']['minimum_bound_m'])
                else:
                    whole=None;status='REFUTED_BY_FCL';w=1
                why='identical closed curve; complete prior spatial bound transfers under time scaling' if whole is not None else 'new native FCL contact under exact time reparameterization'
            row=dict(method=name,category=cat,coverage_status=status,common_lower_mm=1000*common[cat][0],transition_lower_mm=None if cert is None else 1000*cert[0],
                  full_path_lower_mm=None if whole is None else 1000*whole[0],transition_direct_probed_upper_mm=1000*upper,
                  witnessed_contact=w,first_positive_leaves=leaf,first_method_unique_native_queries=probe,proof=why)
            for j,k in enumerate(F):
                row['transition_'+k+'_m']=None if cert is None else cert[j];row['full_'+k+'_m']=None if whole is None else whole[j]
            rows.append(row)
    with (D/'collision_analysis/certificate_comparison.csv').open('x') as o:
        w=csv.DictWriter(o,fieldnames=rows[0]);w.writeheader();w.writerows(rows)
    for n in 'ABC':notes[n]['other_links_transition_m']=stats[n]['nonfinger_whole_box_other_lower_m']
    save(OUT/'all_methods_summary.json',dict(methods=notes,common_lower_m=common['signed_box'].tolist(),limit_radii=read(OUT/'common_check.json')['radii_m'],
             common_strong_source=ref(strongpath),same_clock_grid=ref(OUT/'final_path_binding.json'),compare=ref(D/'collision_analysis/certificate_comparison.csv'),direct_figures=ref(D/'collision_analysis/station_profile_final.csv'),
             physical_error_source_groups=1,physics_steps=0,control_writes=0))
    report(notes,rows,plan)

def report(notes,rows,plan):
    p=[];add=p.append
    add('# 全路径连续鲁棒性与原生碰撞核验\n')
    add('三种方案固定观察构型 A 和 B、两指 −25/+25 mm、沉降后目标位姿、测量相机 URDF、原 SRDF 与固定安装契约。A、B 各含两段新的关节空间直线路径，C 将旧 A→B 曲线重定时为两倍时长。有限关节误差来自同一条历史运行的 22,835 个同步六轴样本。\n')
    add('|方案|A→B 最终时长 s|整盒过渡下界 mm|原生实查上界 mm|全程整盒下界 mm|原生结果|')
    add('|---|---:|---:|---:|---:|---|')
    for n in 'ABC':
        r=next(v for v in rows if v['method']==n and v['category']=='signed_box');u=sum(plan[n]['durations_s'])
        if n in 'AB':
            add(f"|{n}|{u:.3f}|{r['transition_lower_mm']:.6f}|{notes[n]['whole_signed_box_upper_probe_m']*1000:.6f}|{r['full_path_lower_mm']:.6f}|全过渡保持正间隙|")
        else:add(f'|C|{u:.3f}|实证相交|−1.260258（角点33）|实证相交|Link8 与 carton|')
    add('\n共同 A 的角点0距工作台 3.345505444 mm，限制了两条新过渡实际最小间隙的上界。共同前后缀整盒首轮下界为 1.239123290 mm，同场景强化证书提升至 3.130912315 mm。')
    add('\n## 证书覆盖路径与误差的方法\n')
    add('每腿采用端点静止五次时间律，沿关节空间的几何位置随标量进度单调变化。闭区间中心运行原生 MoveIt/FCL，用冻结六轴最大刚体半径的加权绝对关节位移，界定整个路径子区间和误差区域的运动。机器人–环境扣一次位移，自碰扣两次，再扣 10 nm 浮点预留。每段额外扣除 1 ms 最大路径推进量。全部六轴位置限位、两指固定送检值及原生限位反馈均可回读。\n')
    add('16 个确定性误差簇覆盖 22,835 个同步误差，分区文件保存每个原始索引。12 个逐轴极值、64 个角点和既有盒内点各自检查。非对称盒按位移最大的轴二分，与路径区间组成无遗漏的分区。零误差及部分单轴向量可能位于非对称盒外，分别使用独立证书。\n')
    add('主查询覆盖原 ACM 生效后的全体机器人–场景及自碰，包括左右夹指各自对 carton、目标工作台的净距。附加原生 FCL 逐对核验 Link1 至 Link6、Grasp_base、base_link 对三个场景体的 23 个受检对，覆盖全包络与连续空间。固定安装排除保持 base_link↔observed_support。附加查询中的实测指位不影响这些上游连杆的位置。\n')
    add('原站点 CSV 的秒数来自初拟时长。collision_analysis/station_profile_final.csv 将相同空间点换算为最终时间和全程索引。continuous_certificates/final_leaf_times/ 提供每个正证书叶的最终时间。每个 2 ms 样本逐行回读，前 31,681 行和末尾 667 行与冻结基线逐位一致。\n')
    add('## 验证结果与适用范围\n')
    for n in 'AB':
        a=notes[n]
        add(f"- {n} 首轮整盒下界 {a['initial_floor_m']*1000:.6f} mm。按相同精化目标 3.245505 mm、相同 75,000 个新查询上限，复核使用 {a['precision_native']:,} 个中心，剩余 {a['precision_undecided']:,} 个未达精化认证的前沿叶；若未达目标，复用已查中心及首轮完整界覆盖其全域。仍有 {a['final_cells_below_target']:,} 个前沿叶低于精度目标。表中使用覆盖完整的证书。其余连杆对三个场景体的过渡下界 {a['other_links_transition_m']*1000:.4f} mm。")
    add('- C 在原索引 33952、34208 的对应状态分别发生 0.257039 和 0.103852 mm 的 Link8–carton 穿入。固定空间站 68.75% 处，角点33穿入 1.260258 mm，先前的盒内向量穿入 0.248253 mm。完整同步历史样本的全程余量仅 1.9633 nm，12个逐轴极值全程下界为 0.200331 mm。\n')
    add('全类别证据来自 collision_analysis/certificate_comparison.csv。图用 25 个登记同步样本、64角点、12逐轴及旧盒内点的分站值；其抽样最小值与连续下界分列。本轮未测量新轨迹的实际伺服误差，结论适用于单一历史误差源、冻结的静态场景和已声明的误差范围。\n')
    add('## 追溯\n')
    add('父清单与本次 SHA-256 核验在 audit/cert_verified_parent_inputs.json。原生隔离期的源、模型、配置和退出状态见 configs/cert_roster_*.json 及各运行回执。positive_leaves.csv.gz 保存中心距离、分项位移、连续下界和最近对；error_region_membership.jsonl.gz 保存误差成员或盒边界。station_fcl/C_counterexamples.json 保存参考坐标与穿入深度。所有新增结果均来自静态计算，物理积分、控制写入、曝光和硬件连接为零。')
    (D/'reports/全路径连续鲁棒性证书.md').write_text('\n'.join(p)+'\n')
if __name__=='__main__':summarize()

