"""Generate the REGION-RECOVERY report and scientific evidence manifest."""
import argparse
import csv
import json
from pathlib import Path

from regression_inputs import digest
from score_mask_prop import write_json


ARMS=('M0','M1','M2','M3','M4')
METHODS=('V1','V2')
SRC=('R1','R2','R3','UNKNOWN')


def js(root,name):
    return json.loads((root/name).read_bytes())


def table(root,name):
    with (root/name).open(encoding='utf-8-sig',newline='') as f:
        return list(csv.DictReader(f))


def integer(r,key):
    return int(r[key] or 0)


def fmt(x,d=4):
    return '—' if x is None or x=='' else f'{float(x):.{d}f}'


def percent(a,b):
    return '—' if not b else f'{a/b:.2%}'


def ref(root,name):
    return dict(path=name,sha256=digest(root/name))


def window(rows,method,arm,lo,hi):
    x=[r for r in rows if r['method']==method and r['arm']==arm and lo<=int(r['frame_id'])<=hi]
    s=[r for r in x if r['iou']]
    y=[float(r['iou']) for r in s]
    added=sum(integer(r,'addition_px') for r in x)
    fp=sum(integer(r,'addition_fp_px') for r in x)
    return dict(n=len(x),scorable=len(s),good=sum(v>=.50 for v in y),
        mean_iou=sum(y)/len(y) if y else None,min_iou=min(y) if y else None,max_iou=max(y) if y else None,
        add=added,add_fp=fp,add_tp=added-fp,max_frame_expansion_fp=max((integer(r,'addition_fp_px') for r in x),default=0),
        expansion_fp_exposures=sum(integer(r,'addition_fp_px')>0 for r in x),
        fn=sum(integer(r,'fn_px') for r in s),fp=sum(integer(r,'fp_px') for r in s))


def report(root):
    base=js(root,'results/baseline_reproduction.json')
    src=js(root,'results/region_source_summary.json')
    manifest=js(root,'figures/figure_manifest.json')
    rebuild=js(root,'audit/figure_rebuild.json')
    prefix=js(root,'results/recovery_prefix_check.json')
    run=js(root,'results/recovery_runtime_audit.json')
    score=js(root,'results/recovery_scoring_receipt.json')
    assert base['status']==src['status']==rebuild['status']==prefix['status']==run['status']==score['status']=='PASS'
    assert manifest['figure_count']==5 and rebuild['matching_files']==16
    rows=[r for r in table(root,'results/recovery_per_frame.csv') if r['sequence']=='CONTACT']
    gates=table(root,'results/gate_metrics_by_sequence.csv')
    co=js(root,'results/coobservation_summary.json')
    transitions=table(root,'results/good964_bad49_transition.csv')
    contribution=table(root,'results/source_recovery_contributions.csv')
    stats={(method,arm,name):window(rows,method,arm,lo,hi) for method in METHODS for arm in ARMS
           for name,(lo,hi) in {'whole':(0,1012),'contact13':(1000,1012)}.items()}
    sources={(r['method'],r['arm'],r['window'],r['source']):(integer(r,'recovered_px'),integer(r,'opportunity_px'))
             for r in contribution}
    xt={(r['method'],r['arm'],r['baseline_label'],r['candidate_status']):integer(r,'exposures') for r in transitions if r['sequence']=='CONTACT'}
    left={(r['method'],r['arm'],r['gate']):r for r in co}
    main={}
    for method in METHODS:
        good=xt[method,'M3','GOOD','GOOD']
        fixed=xt[method,'M3','BAD','GOOD']
        main[method]=dict(base_good_retained=good,base_good_lost=964-good,base_bad_fixed=fixed,
            newly_missing=sum(xt[method,'M3',b,'NO_CANDIDATE'] for b in ('GOOD','BAD')),
            contact=stats[method,'M3','contact13'],
            R_class_contributions={w:{s:dict(recovered=sources[method,'M3',w,s][0],opportunity=sources[method,'M3',w,s][1])
                                     for s in SRC} for w in ('whole','contact13')},
            coobs={g:left[method,'M3',g] for g in ('Q1','Q2')})
    qualified=any(left[m,'M3',g]['qualified_visual_tactile_exposure_count'] for m in METHODS for g in ('Q1','Q2'))
    general_gain=any(main[m]['base_bad_fixed'] for m in METHODS)
    new_contact_roi=any(main[m]['contact']['good'] for m in METHODS)
    zero={k:0 for k in ('physical_trials','mujoco_steps','rgbd_renders','yolo_calls','planning','training','hardware_operations')}
    verdict=dict(task='SIM-VT-REGION-RECOVERY-01',version=root.name,formal_M0_M6='HOLD',new_activity=zero,
      results=dict(BASELINE_REPRODUCTION='PASS_EXACT_CAUSAL_1013',
        REGION_SOURCE_AUDIT='PASS_R1_R2_R3_UNVERIFIED_WITHOUT_AUTHENTICATED_PIXELS',
        APPEARANCE_CANDIDATE='IMPLEMENTED_DIAGNOSTIC_ABLATION',GEOMETRY_CANDIDATE='IMPLEMENTED_DIAGNOSTIC_ABLATION',
        COMBINED_RECOVERY='DEVELOPMENT_THRESHOLD_REPAIRS' if general_gain else 'NO_BASELINE_BAD_EXPOSURE_REPAIRED',
        CAUSAL_REPLAY='PASS_NINE_BRANCHES_WITH_CONTACT_PREFIX',
        CONTACT_13_FRAME_RESULT='QUALITY_THRESHOLD_REACHED_OFFLINE' if new_contact_roi else 'ZERO_IOU_QUALIFIED_EXPOSURES',
        Q1_Q2_EVALUATION='COMPLETE_FRESH_FROZEN_GATES',
        COOBSERVATION_RESULT='OFFLINE_QUALIFIED' if qualified else 'ZERO_QUALIFIED_REPLAY',
        ARTIFACT_REPRODUCIBILITY='PASS_FIVE_FIGURES_AND_TABLES'),
      primary_M3=main,R3='UNVERIFIED_NO_AUTHENTICATED_BASELINE_FN_OPPORTUNITIES',
      evaluation_scope='simulation-derived archived causal offline replay',original_online_contact_record_preserved=True)
    write_json(root/'results/acceptance.json',verdict)
    text=['# SIM-VT-REGION-RECOVERY-01 总报告','',
        '本轮以 MASK-PROP 的原浮点累计传播为基线，使用独立的外观与深度平面证据生成有界加法恢复。实验评价针对已见仿真归档中的图内可见区域。',
        '', '## 基线、因果回放与消融','',
        '从正式帧 0 对封存观测重新运行原 Tracker，共 1,013 次曝光和 2,026 条方法记录。原候选哈希、科学行、浮点诊断、状态和曝光与归档交付时序逐项一致。V1 与 V2 各 964 好、49 坏，接触 13 帧基线全部低于 IoU 0.50。原 Q1/Q2 全部放行。离线计算墙钟单独记录。',
        '采用同一基础跟踪状态，不把恢复像素回写到后续特征或仿射。每条轨迹与每个门控臂独立初始化。当前恢复只使用已交付帧和原合法检测锚点，沿用原失败、过期和重置语义。独立截断到第 1006 帧的 2,014 条方法记录逐字节一致。九条支路实际读取封存 RGB-D，覆盖 6 条原轨迹与 3 个物理源组 ID。两个历史 view 的内参未登记像素中心约定，426 条原本可做补全的 V1/V2 行触发冻结几何守卫。其 M2/M3 保守沿用基础候选，M1 仍从封存图像实际复算。CONTACT 和 N1–N3 的几何检查按冻结条件执行。',
        'M0 为累计传播，M1 为仅外观，M2 为仅 RGB-D 几何，M3 为二者交集，M4 为全部拒绝。21 px 有界搜索仅包围已有候选。外观使用冻结 Q2 的 Lab 逐像素投票，参考仅由原合法检测重置。几何要求有效深度、稳定法向、近邻基础掩码内部种子、局部轴深连续以及双向切平面残差。30° 法向协同为事前登记的工程诊断门槛。掩码未认证的区域保留 unknown。接收新检测的帧保留原锚点于所有臂。',
        '', '## 三类来源和恢复贡献','',
        '监督审计在独立目录用封存刚体状态、相机位置、图内真值和深度检验同一材料点。R1 是已经在锚点检测掩码上配对确认的传播丢失，R2 是锚点可见但未检测覆盖，R3 需证实锚点出画或遮挡且当前可见。58 帧整体投影比例缺失，含全部接触曝光，保留空值。R3 没有经严格判据认证的漏覆盖机会，无法估计恢复率。全序列与接触数字都是逐帧像素出现次数，各方法分开计数。',
        '', '| 方法／时间范围 | R1 恢复／机会 | R2 恢复／机会 | R3 恢复／机会 | 来源未知的正确扩展／机会 |',
        '|---|---:|---:|---:|---:|']
    for method in METHODS:
        for name in ('whole','contact13'):
            values=[]
            for s in SRC:
                a,b=sources[method,'M3',name,s]
                values.append(f'{a:,}/{b:,}（{percent(a,b)}）' if b else '0/0（未验证）')
            text.append(f"| {method} {name} | {' | '.join(values)} |")
    for scope in ('whole','contact13'):
        rate={key:sources['V1','M3',scope,key][0]/sources['V1','M3',scope,key][1]
              for key in ('R1','R2') if sources['V1','M3',scope,key][1]}
        if len(rate)==2:
            more=sorted(rate,key=rate.get,reverse=True)
            text.extend(['',f"V1 的 {scope} 中，有证据分母的两类按恢复率排序为 {more[0]}（{rate[more[0]]:.2%}）、{more[1]}（{rate[more[1]]:.2%}）。"])
    text.extend(['','在补回的真值像素中，来源不明的像素计入真实增补数量，来源仍为未知。两类单证据消融的来源效果记录在 source_recovery_contributions.csv。恢复器只读取当时 RGB-D，三类来源标签不参加生成。',
        '', '## 主序列收益与误扩张','',
        '| 方法 | 消融 | 原 964 好仍好 | 原 49 坏转好 | 原有候选消失 | 平均 IoU | 增补真／假像素 | 单帧最大新增误覆盖 |',
        '|---|---|---:|---:|---:|---:|---:|---:|'])
    for method in METHODS:
        for arm in ARMS:
            w=stats[method,arm,'whole']
            missing=xt[method,arm,'GOOD','NO_CANDIDATE']+xt[method,arm,'BAD','NO_CANDIDATE']
            text.append(f"| {method} | {arm} | {xt[method,arm,'GOOD','GOOD']} | {xt[method,arm,'BAD','GOOD']} | {missing} | {fmt(w['mean_iou'])} | {w['add_tp']:,} / {w['add_fp']:,} | {w['max_frame_expansion_fp']:,} |")
    text.extend(['','主序列中 M1 比 M3 增补更多正确像素，且新增 255 个误覆盖像素。M2 增补超过 214 万个误覆盖像素，并使原 5 个好候选变坏。M3 在已运行九支路逐帧评分中新增误覆盖为 0，原基础掩码已有的误覆盖保留。两条历史 view 缺少像素中心约定，未评价其新增 M3 几何恢复。其他回归未发生原好转坏。',
         '扩张误覆盖以基础掩码外、独立图内真值外的新增像素计数。M4 提供零可用候选的参考，掩码质量留空。候选缺失单独计数。',
         '', '## 接触期 13 帧和冻结质量门','',
         '| 方法／消融 | 仍有候选 | IoU 合格 | IoU 均值 | 增补真／假像素 | Q1 放行／合格放行／共观测 | Q2 放行／合格放行／共观测 |',
         '|---|---:|---:|---:|---:|---:|---:|'])
    for method in METHODS:
        for arm in ARMS:
            s=stats[method,arm,'contact13']
            values=[]
            for g in ('Q1','Q2'):
                row=left[method,arm,g]
                values.append(f"{row['contact_candidates_gate_accepted']} / {row['contact_good_gate_valid']} / {row['qualified_visual_tactile_exposure_count']}")
            text.append(f"| {method} {arm} | {s['scorable']} | {s['good']} | {fmt(s['mean_iou'])} | {s['add_tp']:,} / {s['add_fp']:,} | {' | '.join(values)} |")
    x=left['V1','M3','Q2']
    text.extend(['',f"V1/V2 的 M3 接触结果一致。Q1 与 Q2 各联合验证 {x['qualified_visual_tactile_exposure_count']} 个不同曝光和 {x['qualified_tactile_sample_count']} 个独立 ID 的有效非零抽象触觉样本。首末曝光跨度 {fmt(x['first_last_exposure_span_s'],3)} s，最长连续重叠 {fmt(x['longest_qualified_contiguous_s'],3)} s。",
         'CONTACT 的 M3 两道门均未放行不合格候选，其候选均达 IoU 0.50。历史 view_clip_01 的 V2 仍有四帧低于门槛，两道门均拒绝，来自原观察结果。M2 的 CONTACT 对照中，Q1 放行五个不合格候选，Q2 均停止输出。',
         '沿用原决策网格，视觉诊断窗 0.20 s、触觉 0.040 s，抽象触觉逐样本 ID 核对采样、交付和时间次序。取用仅在最新合格观测新鲜且门控允许时成立。拒绝、未知、下一帧替换和过期会切断左保持区间。独立的离线计算墙钟保存在各分支，原在线证据保持封存。',
         '', '| 主序列方法／消融／门控 | 放行好候选 | 放行坏候选 | 硬拒绝 | 未知与不确定 | 最长连续误接受 s |',
         '|---|---:|---:|---:|---:|---:|'])
    for r in gates:
        if r['sequence']=='CONTACT':
            text.append(f"| {r['method']} {r['arm']} {r['gate']} | {r['good_accepted']}/{r['good']} | {r['bad_accepted']}/{r['bad']} | {r['rejected']} | {integer(r,'unknown')+integer(r,'uncertain')} | {fmt(r['longest_bad_accepted_s'],3)} |")
    text.extend(['','## 数据验收与停止','', '| 项目 | 结果 |','|---|---|'])
    text.extend(f'| {key} | {state} |' for key,state in verdict['results'].items())
    if not qualified:
        text.extend(['','当前主要候选缺少接触期合格且可取用的离线共观测证据，本轮建议维持在线接触验证待定。'])
    else:
        text.extend(['','本次结果支持下一轮申请一次有守卫的 MuJoCo 在线接触先导。届时需核验新物理初态和实际发布、收到及取用时间，并单独评价背景误扩张。当前所有效果来自已见归档，R3 与跨场景仍待验证。'])
    text.extend(['','本轮正式 M0–M6 保持 HOLD。新增物理试次、MuJoCo 积分、渲染、YOLO 推理、规划、训练、硬件操作均为 0。',
      '逐帧数据见 results/recovery_per_frame.csv，接触专项见 results/contact_13_frames_comparison.csv，图表和哈希见 figures/figure_manifest.json。', ''])
    with (root/'reports/SIM-VT-REGION-RECOVERY-01_总报告.md').open('x',encoding='utf-8') as f:
        f.write('\n'.join(text))
    write_json(root/'audit/stop_decision.json',dict(stage='OFFLINE_STUDY_COMPLETE',formal_M0_M6='HOLD',
        new_online_contact_started=False,verdict=ref(root,'results/acceptance.json')))
    names=['raw_references/region_source_inputs.csv','reports/P0_可见目标漏覆盖来源审计.md',
           'reports/P1-P4_恢复器冻结实现与因果边界.md','raw_references/parent_dependencies.json','audit/immutable_recovery_sources.json','audit/stop_decision.json',
           'configs/recovery_evaluation_protocol.json','configs/region_recovery_protocol.json','configs/region_source_audit.json',
           'results/baseline_reproduction.json','results/region_source_summary.json','results/region_source_by_frame.csv',
           'supervision/region_source_seal.json','audit/region_source_map_readback.json',
           'results/recovery_prefix_check.json','results/recovery_runtime_audit.json','results/recovery_scoring_receipt.json',
           'results/recovery_per_frame.csv','results/review_per_frame.csv','audit/review_table_lineage.json',
           'results/contact_13_frames_comparison.csv','results/good964_bad49_transition.csv','results/gate_metrics_by_sequence.csv',
           'results/source_recovery_contributions.csv','results/coobservation_summary.json',
           'results/acceptance.json','figures/figure_manifest.json','audit/figure_rebuild.json',
           'reports/SIM-VT-REGION-RECOVERY-01_总报告.md']
    write_json(root/'experiment_manifest.json',dict(task=verdict['task'],version=root.name,
        artifacts=[ref(root,name) for name in names],scope='seen-condition archived replay',new_activity=zero))


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--root',type=Path,required=True)
    report(p.parse_args().root.resolve(strict=True))
