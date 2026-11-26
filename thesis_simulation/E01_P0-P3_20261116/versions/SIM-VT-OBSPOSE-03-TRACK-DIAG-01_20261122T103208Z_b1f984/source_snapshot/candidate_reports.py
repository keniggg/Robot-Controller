"""Write auditable candidate comparisons from completed FCL, MuJoCo and joint-feedback records."""
import csv,sys
from pathlib import Path
import numpy as np
sys.path.insert(0,str(Path(__file__).resolve().parent))
from candidate_planning import OUT,ROOT,OLD,read,save,ref,sha,SOURCE,DT

def write_report(name,lines):
    with (ROOT/'reports'/name).open('x') as f:f.write('\n'.join(lines)+'\n')
def main():
    env=read(OUT/'error_bounds.json'); track=read(ROOT/'tracking/error_envelope.json')
    for a,b in [('signed_max','signed_max'),('signed_min','signed_min'),('abs_max','max_abs')]: assert np.array_equal(env[a],track[b])
    oldindex={line.split('  ',1)[1].removeprefix('./'):line[:64] for line in (OLD/'SHA256SUMS').read_text().splitlines() if '  ' in line} if sys.version_info>=(3,9) else {line.split('  ',1)[1].lstrip('./'):line[:64] for line in (OLD/'SHA256SUMS').read_text().splitlines() if '  ' in line}
    sources=[]
    for rel in ('raw/physics/formal_001/physics_trace.jsonl','plans/native_formal_reference.npz','plans/native_formal_reference.json','plans/fcl_actual_references/reference_coverage.json','plans/native_reference_admission.json','configs/formal_dynamics_scope.json','audit/init/independent_camera_settled/observed_start.json','source_snapshot/native_build/native_measured.cpp','source_snapshot/native_build/native_measured'):
        assert oldindex[rel]==sha(OLD/rel);sources.append(dict(asset=rel,sha256=oldindex[rel]))
    save(OUT/'checked_parent_sources.json',dict(inputs=sources,parent_content_index=ref(OLD/'SHA256SUMS'),joint_error_rows=track['steps'],tracking_maxima_and_signs_verified=True))
    for mode in ('plan','nominal','envelope'):assert read(OUT/mode/'isolation_result.json')['passed']
    source=read(SOURCE);f_bias=sum(abs(np.subtract(source['qpos'][6:8],source['ctrl'][6:8])))
    target=env['carton_displacement_bound_m'];npb=read(OUT/'nominal/all_nominal.json');yaw=read(OUT/'envelope/yaw_refinement.json')
    tests=read(OUT/'envelope/empirical_and_independent_probes.json');ep=read(OUT/'fixed_endpoint_whole_mujoco.json')
    ss=next(r for r in ep['cases'] if r['goal']=='A' and r['test']=='empirical' and r['step_or_index']==22835)
    fixed=tests['A']['empirical']['terminal_history_error_22835'];assert fixed['collision'] and fixed['mechanical_bounds_pass'] and ss['flags']['any_active']
    rows=[];seg=read(OUT/'plan/native_path_planning.json')
    labelnames={'ORIG':'原路径','SLOW':'原路减速','VIA_PITCH':'俯仰中间点','VIA_YAW':'侧向中间点'}
    for label in ('ORIG','SLOW','VIA_PITCH','VIA_YAW'):
        n=npb[label]; w=yaw['nominal_global_world_lower'] if label=='VIA_YAW' else n['world_lower'];sl=yaw['nominal_global_self_lower'] if label=='VIA_YAW' else n['self_lower']
        risk=read(OUT/(label+'_convex_route.json'));ints=read(OUT/'nominal'/label/'segments.json')
        r=dict(candidate=label,design=labelnames[label],n_refs=n['rows'],duration_s=(n['rows']-1)*DT,native_nominal_samples=n['n_native'],extra_dense_in_critical=(yaw['exact_2ms_points_checked'] if label=='VIA_YAW' else 0),nominal_fcl_sample_min_mm=1000*n['nominal'],
          nominal_fcl_lower_mm=w*1000,nominal_self_lower_mm=sl*1000,empirical_lower_mm=1000*(w-f_bias-target-env['empirical_max_displacement_m']),
          individual_lower_mm=1000*(w-f_bias-target-env['single_axis_displacement_m']),joint_box_lower_mm=1000*(w-f_bias-target-env['joint_box_displacement_m']),
          joint_box_self_lower_mm=1000*(sl-2*(f_bias+env['joint_box_displacement_m'])),
          max_command_speed_rad_s=max(max(i['vmax']) for i in ints),max_command_acceleration_rad_s2=max(max(i['amax']) for i in ints),
          hull_carton_nominal_sample_min_mm=1000*risk['nominal_sample_min_m'],hull_carton_sparse_empirical_min_mm=1000*risk['empirical_perturbed_min_m'],
          sparse_error_vectors_n=risk['empirical_probes'],hull_carton_sparse_penetration_count=risk['sampled_counterexamples'],
          whole_scene_endpoint_A_failure_mujoco=ss['flags']['any_active'],whole_scene_endpoint_A_failure_fcl=fixed['collision'],nominal_continuous_pass=w>0 and sl>0,
          fixed_start_endpoints_ok=True,original_open_command_ok=True,original_native_planning_pass=seg[label]['passed'],error_envelope_decision='BLOCKED',selected_design_for_future_offline_review_only=label=='VIA_PITCH')
        rows.append(r)
    f=OUT/'candidate_comparison.csv'
    with f.open('x') as stream:
        out=csv.DictWriter(stream,fieldnames=rows[0]);out.writeheader();out.writerows(rows)
    lines=['# 候选轨迹比较','',
     '从同一封存沉降末态出发，保留六轴 A、操作性 B、测量相机、carton、固定安装和独立工作台。所有命令均以原八维控制参考开始，经过 100 步初始保持及 0.500 s 连续桥接到源实测六轴。原双指控制分别为 −0.025 与 +0.025 m，A/B 各保留 667 行。','',
     '| 方案 | 末时刻 s | 粗网格参考数 | 粗网格采样世界最小 mm | 连续世界下界 mm | 经验联合下界 mm | 单轴下界 mm | 联合盒下界 mm |',
     '|---|---:|---:|---:|---:|---:|---:|---:|']
    for r in rows:lines.append('| {design} | {duration_s:.3f} | {native_nominal_samples} | {nominal_fcl_sample_min_mm:.4f} | {nominal_fcl_lower_mm:.4f} | {empirical_lower_mm:.4f} | {individual_lower_mm:.4f} | {joint_box_lower_mm:.4f} |'.format(**r))
    lines+=['','原路径减速按 1.35 倍延长两个运动阶段，端点和联合空间几何路径不变。相同关节路径位置给出相同几何距离，时域重采样引起的数值差异列于 CSV。源轨迹在减速后的真实误差尚无观测。','',
      '俯仰中间点在起点至 A 的 89% 关节线性进度上给 J2/J3 加 0.13/0.04 rad。侧向中间点在同一进度给 J1/J2 加 0.14/0.055 rad。两种中间点均重新向实测源绑定的原生 RRTConnect 和 IPTP 求解，各段真实原生解均仅含两个端点，逐段采用零端速度和加速度的五次轨迹。六轴连续速度、加速度、命令边界、实测开指的自碰和环境均已核对。没有新的力矩响应测量。','',
      '侧向方案的初次 16 ms 间距检查仅得到 %.6f mm 全局名义下界。对 %d 个瓶颈区间的 %d 个实际 2 ms 参考进一步核验，加上其余 %d 个区间，得到 %.6f mm 的正下界。'%(npb['VIA_YAW']['world_lower']*1000,yaw['critical_intervals'],yaw['exact_2ms_points_checked'],yaw['coarse_grid_positive_intervals'],yaw['nominal_global_world_lower']*1000),'CSV 中 nominal_fcl_sample_min_mm 取初次粗网格，侧向方案在加密网格测得的采样世界最小值为 %.6f mm。'%(yaw['sampled_world_min']*1000),'',
      '来源可在 `candidate_trajectories/design.json`、`plan/native_path_planning.json`、`nominal/*/candidate.npz`、`nominal/*/segments.json`、`envelope/yaw_refinement.json` 和 `candidate_comparison.csv` 逐项复算。候选持续时间属于离线设计，旧正式试次身份和预算不适用于派发。']
    write_report('候选观察轨迹比较.md',lines)
    dp={tuple(x['ids']):x for x in ss['contacts']}
    fl={x['a']:x['depth_m'] for x in fixed['contacts']}
    lines=['# 跟踪误差与动态碰撞裕量','',
        '归档 22,835 个非零步的误差均采用当步实测八轴减同索引控制参考。从原机器人三角网格和关节链取得到各表面点的旋转半径上界；对任意点，六项半径乘绝对角偏差，再加两个滑指的绝对偏差，得到位置变化上界。利用同一时刻全向量求最大值为 %.6f mm，单轴扰动最大为 %.6f mm，允许每个轴独立取最坏值后的联合盒界为 %.6f mm。这三个数是单源物理记录支持的工程检查口径。'%(env['empirical_max_displacement_m']*1000,env['single_axis_displacement_m']*1000,env['joint_box_displacement_m']*1000),'',
        '原始 FCL 以固定实测双指位置查询；控制误差以合法开放参考为基线。计算环境下界时另扣双指基线差 %.6f mm 和历史目标刚体位移上界 %.6f mm。自碰下界扣除双倍的机器人表面位移。名义轨迹下界还扣除了 2 ms 控制周期和静态几何采样间隙的连续速度位移。负下界单独表示无法证明正间隙。'%(f_bias*1000,target*1000),'',
        '逐引擎终点反例采用冻结 A 和停机步 22,835 的完整八轴误差。该组合在原 FCL 关节范围内，双指开放参考不变。MuJoCo mj_forward 产生 Link7–工作台（几何 18/23）与 Link8–工作台（几何 20/23）活动约束，接触深度分别 %.6f 与 %.6f mm。FCL 在同一八轴组合下报告同两对，所返回接触点的深度分别为 %.6f 与 %.6f mm。接触几何与求解方法会改变深度数值。此处的反例是将已有误差置入未实际到达的 A 后的静态构型；当次正式实际碰撞发生在 move_A 的 Link8–carton。'%(abs(dp[(23,18)]['contact_dist_m'])*1000,abs(dp[(23,20)]['contact_dist_m'])*1000,fl['Link7']*1000,fl['Link8']*1000),'',
        'A 处选取的 25 个真实历史联合误差中 20 个发生工作台碰撞，B 处这 25 个未发生。在 A/B 分别检查全部 22,835 个历史误差向量的 Link8–carton 单对几何，最小间隙分别 %.6f/%.6f mm；两处单对间隙均掩盖不了 A 处的工作台反例。候选沿途还按 120 行及名义最小点做有限联合误差探针，各方案的 Link8–carton 均出现负有符号距离。各候选时间长度不同，稀疏探针的计数不可作碰撞概率或方案优越率。'%(read(OUT/'fixed_endpoint_A.json')['historical_mixture_min_m']*1000,read(OUT/'fixed_endpoint_B.json')['historical_mixture_min_m']*1000),'',
        '原停机采样的控制/实测混合也在原生 FCL 中独立读回。保持当步 carton 位姿，仅按四种组合替换六轴和双指。参考六轴对应正间隙约 6.80468 mm。实测六轴对应 Link8–carton 接触，使用参考双指时为 4.018174 µm，实测双指时为 4.021375 µm。原 MuJoCo 正式接触为 3.620420 µm。离线只读探针单独编译并链接原 MoveIt/FCL，原模型、规划器和守卫保持冻结。初次只读探针异常退出，未产生可分析结果；原始错误保存在 `failed_plan_r2_readonly_probe`，修正为构造场景时提交归档目标位姿，并只对分离构型查询净距。成功回执位于 `plan/stop_actual_fcl.json`。','',
        '原生名义检查、独立八轴探针、冻结模型静态约束、稀疏精确凸几何和单源误差界的证据独立保存在 `nominal`、`envelope`、`fixed_endpoint_whole_mujoco.json`、`*_convex_sparse.csv` 与 `error_bounds.json`。']
    witness_summary={}
    for g in ('A','B'):
        witness_summary[g]={}
        for kind in ('empirical','single_axis','joint_box_corner'):
            native_row=tests[g][kind];case=native_row['first_counterexample']
            rows=read(OUT/'envelope'/(g+'_summary.json'))
            within=[v for v in rows if v['test']==kind and v['mechanical_bounds_pass'] and v['collision']]
            witness_summary[g][kind]=dict(tested=native_row['count'],within_limits_collision=len(within),first_within_limits=within[0] if within else None)
    lines+=['','同一 A 的三类包络各自提供限位内碰撞反例。原生 FCL 在 25 个实际联合向量中发现 %d 个，在 16 个单轴正负扰动中发现 %d 个，在 256 个双向独立角点中发现 %d 个。单轴反例仅使 J2 向负方向偏移 0.012958696 rad，其余七轴保持名义。联合盒反例包含原轨迹未必共同出现的分量极值。B 的相同三组有限探针均为零碰撞，这些检查不证明 B 对盒内每个连续状态都有正裕量。' % tuple(witness_summary['A'][c]['within_limits_collision'] for c in ('empirical','single_axis','joint_box_corner'))]
    save(OUT/'admission_decision.json',dict(motion_admission='BLOCKED',unique_development_candidate='VIA_PITCH',authorized_candidate=None,complete_source_groups=1,candidates=list(npb),endpoint_witness_summary=witness_summary,fcl_nominal_all_four_continuous=True,candidate_comparison=ref(f),static_steps=0,physics_trials=0,rgbd=0,yolo=0,hardware=0,M0_M6='HOLD'))
    write_report('动态碰撞裕量与双引擎反例.md',lines)
    write_report('下一次观察试验准入建议.md',['# 下一次观察试验准入建议','','**运动准入 BLOCKED。** 四条名义路径的静态连续碰撞检查通过。共同目标 A 与单源已观测的误差向量构成限位内工作台碰撞反例，四条方案的整机误差包络均不合格。','',
       '仅保留俯仰中间点方案作下一轮离线比较对象。其名义连续世界下界约 2.230 mm，高于本轮另外三条，但 A 处反例仍然存在。直接延长原路径用时没有改变几何最小间隙，现有轨迹也不足以验证减速后伺服误差会缩小。','',
       '若保留 A，应先以独立且与 A 接近/持位有关的来源，证明实际伺服偏差只占据足够小的可行子域，并重新验证原平台连续全场碰撞和在线反馈停止保护。若无法提供这一证据，需要另行授权改变最终观察构型并重新核实观察条件。不得用当前未到达 A 的负结果给新试次签发许可。','',
       '本轮只进行了封存数据分析、静态 FK/FCL、约束构造及离线采样。新增 MuJoCo 积分、物理试次、曝光、YOLO 前向和硬件连接均为 0。正式 M0–M6 继续 HOLD。'])
if __name__=='__main__':main()

