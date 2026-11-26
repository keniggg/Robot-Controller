"""Cross-link original FCL / KDL / IPTP receipts to each frozen geometric question."""
from collections import Counter
import csv
import json
from pathlib import Path
import xml.etree.ElementTree as ET
from native_pair_routes import ROOT,MODEL,read,ref,sha,save
G=ROOT/'geometry'
P=ROOT/'plans'
OUT=ROOT/'kinematics'


def dump_csv(path,records):
    keys=list(dict.fromkeys(k for row in records for k in row))
    with path.open('x',encoding='utf-8',newline='') as f:
        writer=csv.DictWriter(f,keys)
        writer.writeheader()
        for row in records:
            writer.writerow({k:json.dumps(v,ensure_ascii=False,separators=(',',':')) if isinstance(v,(list,dict)) else v for k,v in row.items()})


def main():
    ledger=read(ROOT/'configs/native_candidate_ledger.json')
    ik_file=P/'native_kdl/readback.json';ik=read(ik_file)
    ik_rows={alias:v for v in ik['rows'] for alias in v['aliases']}
    initial=read(OUT/'current_support_source.json');q_meas=initial['qpos'];fixed_ref=initial['ctrl'][6:8]
    arm_names=['Joint%d'%i for i in range(1,7)]
    mjcf=ET.parse(MODEL)
    qlim={j.get('name'):[float(x) for x in j.get('range').split()] for j in mjcf.findall('.//worldbody//joint') if j.get('range')}
    cfg=read(G/'finalists.json'); aid=cfg['A_id']; assert aid in ik_rows
    records=[]; edge_rows=[]
    aux=[dict(id=n,role='A_aux',q=read(G/'aux_far.json')[key]['q_rad'],geometry_eligible=True,
              source_reason='far-view sensitivity only',prior='fcl_aux_pairs',edge=None if n=='previous_A' else ['previous_A','corrected_A'])
         for n,key in [('previous_A','original'),('corrected_A','corrected')]]
    allphysics=ledger['records']+aux
    stages=set()
    for x in allphysics:
        name=x['id'];stage=P/(x.get('prior') or ('fcl_'+x['shard']));stages.add(stage)
        assert read(stage/'isolation_result.json')['passed']
        alias='A' if name==aid else name
        endpoint=stage/('endpoint_'+alias+'_result.json')
        raw=read(endpoint);q=x['q'];inv=ik_rows[name];is_valid=raw['endpoint_valid']=='true'
        aj={j:float(raw['endpoint_measured_finger_full_readback'][j]) for j in arm_names}
        assert [aj[j] for j in arm_names]==q
        assert [float(raw['endpoint_measured_finger_full_readback'][j]) for j in ('left_finger','right_finger')]==q_meas[6:8]
        margins=[min(v-qlim[j][0],qlim[j][1]-v) for j,v in zip(arm_names,q)]
        world=raw['world_pair_distances'] or []; mechs={}
        for group in ('Grasp_base','Link7','Link8'):
            for env in ('observed_support','carton_work_support','diagnostic_target'):
                match=[row for row in world if set([row['a'],row['b']])=={group,env}]
                mechs[group+'__'+env+'_m']=float(match[0]['distance_m']) if is_valid and match else None
        summary=read(stage/'route_summary.json')
        hits=[x for x in summary['edges'] if x['end']==alias]
        edge=hits[0] if hits else None
        if x['edge'] is not None: assert edge is not None
        status='ENDPOINT_AUXILIARY_ONLY' if x['role']=='A_aux' and not edge else 'PATH_NOT_ADMITTED_GEOMETRY' if not edge else 'PASS' if edge['accepted'] else edge.get('reject_reason','REJECTED')
        qlimit={j:v for j,v in zip(arm_names,margins)}
        r=dict(candidate_id=name,role=x['role'],geometry_path_eligible=x['geometry_eligible'],geometric_reason=x['source_reason'],
            q_rad=q,measured_finger_m=q_meas[6:8],fixed_finger_reference_m=fixed_ref,mechanical_limit_pass=raw['within_mechanical_bounds']=='true',
            arm_mechanical_margin_rad=qlimit,min_arm_mechanical_margin_rad=min(margins),T_base_tool0_row_major=list(map(float,raw['tool0_endpoint'])),
            source_id=initial['independent_physics_source'],native_endpoint_valid=is_valid,
            world_clearance_m=float(raw['world_min_m']) if is_valid else None,self_clearance_m=float(raw['self_min_m']) if is_valid else None,
            nearest_world_pair=[raw['world_min_a'],raw['world_min_b']] if is_valid else None,actual_collision_pairs=raw['endpoint_contacts'] or [],
            kdl_solved=inv['solved'],kdl_status=inv['stop'],kdl_solution_q=inv.get('native_q_rad'),kdl_translation_error_m=inv.get('translation_error_m'),
            kdl_rotation_error_deg=inv.get('rotation_error_deg'),path_status=status,
            source_endpoint=str(endpoint.relative_to(ROOT)),endpoint_sha256=sha(endpoint),**mechs)
        if edge and 'native_receipt' in edge:
            legs=edge['bounded_linear_geodesics'];qualified=all(z['qualified'] for z in legs)
            er=dict(candidate_id=name,begin=edge['begin'],end=edge['end'],original_rrt_solved=edge['original_solved'],iptp_duration_s=edge['IPTP_duration_s'],
                waypoints=edge['waypoints'],native_dense_checks=edge['dense_postcheck_count'],continuous_proof=qualified,
                sample_queries=sum(a.get('sample_count',0) for a in legs),continuous_world_lower_m=min(a['continuous_world_lower_m'] for a in legs) if qualified else None,
                continuous_self_lower_m=min(a['continuous_self_lower_m'] for a in legs) if qualified else None,
                receipt=edge['native_receipt']['path'],sha256=edge['native_receipt']['sha256'])
            edge_rows.append(er)
            r.update(path_time_s=er['iptp_duration_s'],ompl_geometry_continuous_lower_world_m=er['continuous_world_lower_m'],ompl_geometry_continuous_lower_self_m=er['continuous_self_lower_m'])
        records.append(r)
    # No-q rows are retained in their own register, without synthetic joint values or FCL results.
    with (G/'A_search.csv').open() as f:
        no_q=[dict(candidate_id=x['candidate_id'],geometric_reason=x['reason'],q_status='NO_SUPPLIED_JOINT_SOLUTION',
            endpoint_status='UNAVAILABLE',path_status='NOT_ADMITTED') for x in csv.DictReader(f) if x['candidate_id'] in ledger['missing_arm_solutions']]
    dump_csv(OUT/'native_candidate_audit.csv',records)
    dump_csv(OUT/'A_without_joint_solution.csv',no_q)
    dump_csv(P/'native_directed_paths.csv',edge_rows)
    grouped={}
    for kind in ('A','B','A_aux'):
        subset=[r for r in records if r['role']==kind]
        grouped[kind]=dict(candidates=len(subset),valid_endpoints=sum(r['native_endpoint_valid'] for r in subset),
            arm_bounds_pass=sum(r['mechanical_limit_pass'] for r in subset),kdl_solved=sum(r['kdl_solved'] for r in subset),accepted_paths=sum(r['path_status']=='PASS' for r in subset))
    isolations={str((stage/'isolation_result.json').relative_to(ROOT)):ref(stage/'isolation_result.json') for stage in sorted(stages)}
    isolations['native_kdl']=ref(P/'native_kdl/isolation_result.json')
    failures={str((P/n/'endpoint_start_result.json').relative_to(ROOT)):ref(P/n/'endpoint_start_result.json') for n in ['fcl_main_A','fcl_aux']}
    summary=dict(by_role=grouped,total_distinct_pose_targets=len(records),explicit_refinement=read(G/'refinement.json')['candidate_id'],
        fresh_state=ref(OUT/'current_support_source.json'),no_spatial_solution_A=len(no_q),
        endpoint_source_code=ref(ROOT/'source_snapshot/native_pair_build/native_measured.cpp'),measured_geometry_query_tool=ref(ROOT/'source_snapshot/native_pair_build/native_measured'),
        diagnostic_dispatch_correction=ref(ROOT/'source_snapshot/native_pair_build/build.json'),initial_dispatch_failures=failures,
        successful_isolations=isolations,readback_ledger=ref(OUT/'native_candidate_audit.csv'),
        native_ik=ref(ik_file),native_paths=ref(P/'native_directed_paths.csv'),passed_planning_only=True,
        physical_new_steps=initial['step_count'],new_motion_steps=0,yolo=0,observations=0,new_render=0)
    assert grouped==dict(A=dict(candidates=26,valid_endpoints=11,arm_bounds_pass=26,kdl_solved=11,accepted_paths=3),
        B=dict(candidates=39,valid_endpoints=39,arm_bounds_pass=39,kdl_solved=39,accepted_paths=33),
        A_aux=dict(candidates=2,valid_endpoints=2,arm_bounds_pass=2,kdl_solved=2,accepted_paths=1))
    assert len(edge_rows)==37 and all(x['continuous_proof'] for x in edge_rows)
    save(OUT/'native_acceptance.json',summary)
    select=[aid, 'B-strict_max-09','B-strict-fullwindow-line','B-strict_margin-10','B-OP-compromise-925-0','B-OP-camera_pitch-925','corrected_A']
    t=["| 构型 | 最近机器人–环境 / mm | 含相机的掌部–目标 / mm | 规划起点 | 规划时长 / s | 整条路径对环境的保守下界 / mm |","|---|---:|---:|---|---:|---:|"]
    for name in select:
        r=next(x for x in records if x['candidate_id']==name); e=next(x for x in edge_rows if x['candidate_id']==name)
        t.append(f"| {name} | {1000*r['world_clearance_m']:.4f} | {1000*r['Grasp_base__diagnostic_target_m']:.4f} | {e['begin']} | {e['iptp_duration_s']:.4f} | {1000*e['continuous_world_lower_m']:.4f} |")
    text="""# 原生运动学、FCL 与独立支撑初态

新 A 及四个既定 B、一个严格全窗边界细化 B 都在本轮实测场景中取得原生碰撞与路径回执。正式观察、扰动、闭合、渲染和 YOLO 调用均为 0。已完成的物理积分为单次独立固定参考沉降 **128 步（0.256 s）**。初始支撑缺失由原守卫现场检测，首次活动支撑在第 1 步，第 28–128 步进入规定的稳定窗口；末态支撑力 0.051499 N。独立恢复核对全部 146 个积分分量、固定安装、支撑和速度守卫。[本轮来源和末态](../kinematics/current_support_source.json) · [原 worker 沉降回执](../raw/independent_settled/settling_result.json)

使用本轮独立产生的源文档，身份与上轮不同。两次确定性模拟得到相同的积分向量 SHA-256 `83d826086a913604d19cd64fa38e487248c291d40656c9008d514283846281cb`。原生 MoveIt 1.1.16/FCL 0.6.1 world 使用新目标和桌面真实位姿。两指实测 −24.99954625、+25.00044422 mm，固定引导参考 −25/+25 mm。原生检查按实测双指分别导入。机械限位与固定参考的命令限位均可追溯。[原始新状态](../audit/init/independent_camera_settled/observed_start.json) · [源清单](../configs/native_source_provenance.json)

## 逐候选结果

| 登记范围 | 有六轴解 | FCL 端点通过 | 原生 KDL 单次解出 | 原生规划及连续几何复核通过 |
|---|---:|---:|---:|---:|
| A 探索 | 26 | 11 | 11 | 3 |
| B 探索 | 38 | 38 | 38 | 32 |
| B 严格边界细化 | 1 | 1 | 1 | 1 |
| 上轮远距 A 的原点和小修正 | 2 | 2 | 2 | 1 条原点到修正点路径 |

98 条 A 几何记录中还有 72 条缺少实际关节解，均保留原因。26 个有解 A 的原关节机械限位全部通过；15 个姿态的夹指实际碰入工作台或目标，原生 FCL 返回了配对与穿透深度。8 个无碰撞的 A 未达到几何准入。6 个操作性 B 未在稳定观察窗口保持 90%，仅做端点检查。合格 A 从恢复起点独立规划，每个 B 从选定 A 单独规划。辅助路径从原远距 A 出发。共同姿态的两个研究角色共用同一条原生回执。[67 个实际构型](../kinematics/native_candidate_audit.csv) · [72 条缺解记录](../kinematics/A_without_joint_solution.csv) · [37 条有向路径](../plans/native_directed_paths.csv)

KDL 以新沉降起点的关节姿态为初始猜测，对 67 个不同原生 FK 工具位姿逐个按原 0.2 s 上限求解，并按原 FCL 回调校验。52 个有无碰撞解；15 个在单次请求内无解。原生 KDL 解与候选原始六轴以及目标位置/姿态误差分字段保存。有限时限无解只描述本次求解结果。[原生 IK 实际输出](../plans/native_kdl/readback.json)

"""+"\n".join(t)+"""

所有实际规划采用原 RRTConnect、原 IPTP 和原全机械限位，规划时限 5 s，速度/加速度缩放 0.15/0.20。原生规划返回后对每条连续关节线段独立复核。若 rᵢ 为原 URDF、碰撞 STL 及固定双指延伸给出的上游转轴至任一下游点保守距离，n 为子区间数，则到最近 FCL 样点的单点位移至多 Σrᵢ|Δqᵢ|/(2n)。环境净间隙扣除此项，自碰净间隙扣除两倍，再各扣 10⁻⁸ m。所列下界覆盖当前固定场景、原 ACM 保护的几何关节段。伺服跟随误差和实机安装误差未在本轮测量。33 个 B 分支中保留本轮有限搜索已验证的局部最佳构型，即使几何对照未达到 90%，其物理逆解和规划仍照实记录。

相机碰撞几何随原 measured-camera 的 `Grasp_base` 与掌部同属一个碰撞组件；该组件的最小距离是相机部分净间隙的保守下界。表中报告整个组件对目标的距离，各本体与目标、工作台、安装座的分对距离和所有原始拒绝均可查。原有安装 ACM 仅允许 base_link ↔ observed_support，保留工作台与移动连杆、双指、目标及原自碰检查。首次只读补充查询由原外层分派明确拒绝 `unsupported operation in research binary`，未进入新配对读数；在研究副本中登记这个只读操作后，原 FCL 判定与原规划分支字节保留。前后实测回执与构建哈希均已保留。[阶段核查与来源](../kinematics/native_acceptance.json)
"""
    (ROOT/'reports/原生运动学及规划报告.md').write_text(text)
    print(grouped)


if __name__=='__main__':
    main()

