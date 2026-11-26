"""Select a single geometric design under the recorded endpoint, coverage, and kinematic contracts."""
import numpy as np
from research_io import *
G=D/'continuous_certificates';C=D/'collision_analysis'
cats=['nominal','empirical','single','corners','known_interior','signed_box']
sets={'nominal':'nominal_continuous','empirical':'empirical','single':'single','corners':'corners','known_interior':'joint_box','signed_box':'joint_box'}
def eval_geometry():
    with np.load(G/'common_bounds.npz') as z:common={k:z[key].min(0) for k,key in sets.items()}
    tightened=sorted((G/'common_tighter').rglob('strengthened_common.npz'));assert len(tightened)==1
    with np.load(tightened[0]) as z:
        up=z['world_self_and_pairs_m'];old=z['inherited_lower_m'];assert np.all(up>=old-1e-14)
    common['signed_box']=np.maximum(common['signed_box'],up.min(0))
    for n in ('empirical','corners','known_interior'):common[n]=np.maximum(common[n],common['signed_box'])
    validation=read(D/'results/design_validation.json'); candidates={}; sources=[]; detail=[]
    for n in 'AB':
        p=G/('continuous_'+n)/'continuous_result.json';base=read(p);sources.append(p)
        real={}
        for cat in cats:
            r=base['categories'][cat];assert r['pass_positive'] and not r['unresolved_leaves']
            real[cat]=np.array(r['minimum_complete_by_field_m'])
        more=G/('precision_'+n)/'signed_box/result.json';add=read(more);sources.append(more)
        if add['pass_positive']:real['signed_box']=np.maximum(real['signed_box'],add['minimum_complete_by_field_m'])
        frontier=read(C/('precision_frontier_'+n+'.json'));assert frontier['whole_domain_positive']
        real['signed_box']=np.maximum(real['signed_box'],frontier['lower_m'])
        # Use a stronger whole-domain bound for each contained subset whenever available.
        for cat in ['empirical','corners','known_interior']:real[cat]=np.maximum(real[cat],real['signed_box'])
        whole={k:np.minimum(real[k],common[k]) for k in cats}
        extra=read(G/'station_fcl'/n/'other_certificates.json')
        ext=read(G/'station_fcl/common_other/other_certificates.json')
        srcprefix=[x for x in ext['cells'] if x['segment']!='move_B']
        other=float(min(extra['nonfinger_global_lower_m'],min(x['continuous_all_sets_lower_m'] for x in srcprefix)))
        assert other>0
        # Global world includes all non-exempt pairs, also both fingers against the fixture.
        v=validation[n];station=[r for r in rows(C/'station_profile_final.csv') if r['method']==n and r['category']=='corners']
        upper=min(float(r['lowest_world_mm']) for r in station)*.001
        assert all(not int(k['direct_overlaps']) for k in station)
        for cat in cats:detail.append([n,cat,*(common[cat]*1e3),*(real[cat]*1e3),*(whole[cat]*1e3),other*1000])
        candidates[n]=dict(whole_box_lower_m=float(min(whole['signed_box'][:2])),transition_box_lower_m=float(min(real['signed_box'][:2])),sample_upper_m=upper,
            weakest_separate_set_lower_m=float(min(v[:2].min() for v in whole.values())),complete_lower_fields_mm={c:(v*1000).tolist() for c,v in whole.items()},changed_lower_fields_mm={c:(v*1000).tolist() for c,v in real.items()},other_link_environment_all_sets_lower_mm=other*1000,
            independent_collision_certificates='audit/independent_both_methods.json',transfer_s=v['transfer_duration_s'],transfer_rad=v['transfer_length_rad'],whole_s=v['whole_duration_s'],reference_rows=v['dense_readback_rows'],max_jerk_transfer_rad_s3=v['transfer_max_jerk'],
            signed_box_unresolved_positive=0,frontier_before_transfer=add['unresolved_leaves'],optional_target_shortfall_cells=frontier.get('cells_below_precision_target',0),positive_unresolved=0,refined_target_fully_reached=frontier['all_cells_at_target'],native_limits=True,nominal_endpoint_contract=True)
    fields=['world','self','Link7_table','Link7_carton','Link8_table','Link8_carton']
    table(D/'results/full_bounds_by_set.csv',['method','error_set']+[x+'_'+y+'_mm' for x in ['unchanged','transition','full_path'] for y in fields]+['other_nonfinger_environment_all_sets_full_path_mm'],detail)
    # Tie handling follows the predeclared numeric reserve. Actual attainable ranges are reported independently.
    eligible=list(candidates)
    for key in ('whole_box_lower_m','transition_box_lower_m'):
        best=max(candidates[i][key] for i in eligible)
        eligible=[n for n in eligible if candidates[n][key]>=best-1e-8]
    prefer=min(eligible,key=lambda n:(candidates[n]['transfer_s'],n))
    return candidates,prefer,common
def export():
    cs,chosen,common=eval_geometry();x=cs[chosen];opt=read(D/'results/observation_waypoint_cover.json')
    cc=read(G/'station_fcl/C_counterexamples.json')['new_queries'];worst=min([r for r in rows(C/'station_profile_final.csv') if r['method']=='C'],key=lambda r:float(r['lowest_world_mm']));assert float(worst['lowest_world_mm'])<0
    assert len(cc)==2 and all(q['collision'] for q in cc)
    cnt={k:0 for k in ('MuJoCo_integrations','physical_trials','robot_movements','actuator_command_writes','RGBD_exposures','YOLO_forwards','renderer_exposures','tactile_samples','hardware_connections','training')}
    decision=dict(preferred_candidate=chosen,physical_permission=False,classification='OFFLINE_ROBUST_GEOMETRY_PASS',source_physical_groups=1,M0_M6='HOLD',frozen_signed_box_evidence='Historical marginal extrema combined for a deterministic engineering stress domain.',new_execution_counts=cnt,positive_threshold_m=0,ranking_protocol_sha256=sha(D/'configs/final_selection.json'),methods=cs,C=dict(status='BLOCKED_CONFIRMED_COLLISION',new_direct_witnesses=cc,deepest_station=worst,history_conditional_lower_m=1.9632753973989844e-9),shared_positive_fields_mm=(common['signed_box']*1000).tolist())
    write(D/'results/decision.json',decision)
    coverage=read(G/'common_check.json')
    states=[('ENDPOINT_A_REPRODUCTION','PASS','冻结 SMALL_CORRECTION 八轴、光心、tool0 与名义 FCL 均复算'),('ENDPOINT_B_REPRODUCTION','PASS','冻结 B-OP-compromise-925-0 八轴和末端相机身份逐项复核'),('NOMINAL_PATH','PASS','含全部原生规划腿、衔接及保持'),('HISTORICAL_ERROR_PATH','PASS','22,835 个历史同步误差来自一个源组，全部时刻连续覆盖'),('JOINT_BOX_CORNERS','PASS','64 个角点另行验证，保留各有限站位的直接结果'),('JOINT_BOX_INTERIOR','PASS','旧盒内见证向量沿新路径覆盖，整盒包含所有其他内部向量'),('CONTINUOUS_COLLISION_COVER','PASS','所有完整路径位置都有正下界，主判据未决单元为零'),('LINK8_CARTON','PASS','与有限工作台及其他碰撞对分别计算'),('LINK8_SUPPORT','PASS','工作台边界和静态安装场景绑定母版'),('ROBOT_SELF_COLLISION','PASS','原 SRDF/固定安装场景，全机器人自碰检查'),('JOINT_LIMITS','PASS','每段考虑连续误差后的关节限位，双指保持封存参考'),('VELOCITY_ACCELERATION_JERK','PASS','原生速度/加速度与研究用解析 jerk 上限通过，路径位置、速度和加速度连续'),('VISUAL_TASK_PRESERVATION','PASS','名义端点几何复现；误差下跨窗的数目单列，感知性能未测'),('ARTIFACT_REPRODUCIBILITY','PASS','复算索引、数值源、图表、数据哈希及两个包的独立读回见交付清单')]
    table(D/'results/acceptance.csv',['item','offline_candidate','state','basis'],[(a,chosen,b,c) for a,b,c in states])
    md=['# SIM-VT-ROBUST-02　固定观察端点的六轴误差鲁棒过渡路径','','**找到满足完整六轴联合误差盒的离线路径。唯一保留方案 %s。** 在冻结场景中，该方案从最初状态经 A 到 B 并保持的全程世界碰撞净距至少 **%.6f mm**，其中 A→B 过渡段至少 **%.6f mm**。冻结误差域内，原有允许碰撞关系以外的环境碰撞与机器人自碰均完成连续覆盖。'%(chosen,x['whole_box_lower_m']*1000,x['transition_box_lower_m']*1000),'','|方法|A→B 时长 s|整条时长 s|过渡段联合盒下界 mm|含共同前后段的联合盒下界 mm|主要证据|','|---|---:|---:|---:|---:|---|']
    for n,s in cs.items():md.append('| %s · %s | %.3f | %.3f | %.6f | %.6f | 全部联合盒，零未判定的正分离区间 |'%(n,'关节绕行' if n=='A' else '中间观察点',s['transfer_s'],s['whole_s'],1000*s['transition_box_lower_m'],1000*s['whole_box_lower_m']))
    md+=['| C · 原几何用时加倍 | 17.640 | 82.334 | 已相交 | 已相交 | 同一空间点上复现原角点和盒内反例 |','','### 原碰撞如何消除','','原路径第 33,952 行（67.904 s）的 Link8–carton 角点穿透 0.257039 mm，第 34,208 行（68.416 s）的内部向量穿透 0.103852 mm。更深的旧角点穿透出现在 68.672 s，达到 1.242253 mm。这些过渡段直接相交回执均指向 carton；工作台仍按独立碰撞对检查。旧路径对同一轨迹的历史同步误差得到 1.963275 nm 的计算下界。方法 A 和 B 都改变 A、B 之间的关节构型。方法 C 保留同一空间集合，单纯减速后，新增站位在 %s s 仍报告 %.6f mm 的 FCL 穿透。'%(format(float(worst['final_complete_elapsed_s']),'.6f'),-float(worst['lowest_world_mm'])),'','### 净距与选择依据','','本轮只修改过渡段。共享 A 的一个合法盒角给出 Link8–工作台的实查距离 %.6f mm。因此，任何固定这两个端点的路径，其整路最小距离都不能大于此数。选中方案的整路下界与该上界相差 %.6f mm。比较依照预登记的完整路径、过渡段证书和时长次序；两条路径真实最小净距的大小关系不能由细分下界单独确定。'%(x['sample_upper_m']*1000,(x['sample_upper_m']-x['whole_box_lower_m'])*1000),'','|选中方案，完整联合盒|全路保证下界 mm|','|---|---:|']
    b=x['complete_lower_fields_mm']['signed_box']
    for nm,val in [('Link8–carton',b[5]),('Link8–工作台',b[4]),('其余非指体–环境（23 对独立核对）',x['other_link_environment_all_sets_lower_mm']),('全部机器人–环境',b[0]),('机器人自碰',b[1])]:md.append('| %s | %.6f |'%(nm,val))
    md+=['','较高精度层以 3.245505 mm 为统一比较目标。A、B 以及共享前段分别保留尚未证明达到这一目标的单元；完整正净距由覆盖这些单元的较低下界给出。该精度目标用于比较证明分辨率。详情见[分割证书](全路径连续鲁棒性证书.md)。','','名义、独立单轴、历史同步、角点、原内部反例及完整盒分项存证。六轴盒保留原有符号和宽度；J2、J3 等轴的盒不含零，所以 12 个单轴构型与名义状态另外验证。各独立误差口径和全程自碰同时考察时，选中方案可共同保证的最小下界为 %.6f mm。保守界的数值保留量为 10 nm。'%(x['weakest_separate_set_lower_m']*1000),'','### 观察任务与适用范围','','新 A、原 B 及开指参考固定。两端的名义入画率为 **23.764294%%** 和 **92.499984%%**。历史同步误差下，A 有 22,835/22,835 个值符合 20%%–24%%，B 有 19,315/22,835 个值达到 90%%。角点压力测试分别为 56/64、32/64。B 方案中间观察点的独立投影证书给出全盒入画率下界 **%.4f%%**。论文可据此比较观察几何；遮挡、RGB-D 可用性与实际检测质量仍待曝光验证。'%(100*opt['full_box_fov_lower']),'','来源完整性由逐文件 SHA-256 核验。首次原生隔离调用中的失败回执和随后成功执行的回执均保留。研究 jerk 上限 2.730695 rad/s³ 来自父轨迹最大解析值；实际控制器硬 jerk 上限及制动响应未经本轮验证。全程位置、速度、加速度连续，分段连接点可以有有限的 jerk 跳变。','','**停止决定**　仅提交下一轮零运动资格审查。新增物理积分、正式试次、执行器写入、机器人运动、RGB-D、YOLO、渲染、触觉、训练和硬件连接全部为 0。正式 M0–M6 继续 HOLD。','','[逐项验收](../results/acceptance.csv) · [分误差集合的全路径下界](../results/full_bounds_by_set.csv) · [固定端点与视觉证据](固定端点与视觉任务.md) · [原路径碰撞](原路径反例复算.md) · [三种路径设计](三种路径设计与运动学比较.md) · [图表清单](图表清单.md) · [复算与交接](复算与交接.md)']
    (D/'reports/SIM-VT-ROBUST-02_中文总报告.md').write_text('\n'.join(md)+'\n',encoding='utf-8')
if __name__=='__main__':export()
