"""Recount and report the frozen B-branch comparison and Q03 acceptance."""
import csv
import hashlib
import json
from pathlib import Path
from collections import defaultdict
import argparse

BASE='results/baseline/causal_replay_receipt.json'
SCORES='results/regression_metrics/regression_exposure_results.csv'
GATES='results/regression_metrics/regression_gate_metrics.csv'
CONTACT='results/regression_metrics/regression_coobservation.csv'


def js(p):
    return json.loads(p.read_bytes())


def table(p):
    with p.open(encoding='utf-8-sig',newline='') as f:
        return list(csv.DictReader(f))


def sha(p):
    return hashlib.sha256(p.read_bytes()).hexdigest()


def json_out(p,v):
    with p.open('x',encoding='utf-8') as f:
        json.dump(v,f,ensure_ascii=False,indent=2,allow_nan=False);f.write('\n')


def perhaps(row,key):
    a=row[key]
    return float(a) if a not in (None,'') else None


def pct(r,k):
    x=perhaps(r,k)
    return '—' if x is None else f'{x:.1%}'


def num(value, precision=3):
    return '—' if value in (None,'') else f'{float(value):.{precision}f}'


def path_ref(root,name):
    path=root/name
    return dict(path=name,sha256=sha(path))


def series(row):
    return row['sequence'],row['branch'],row['method']


def report(root):
    verify=js(root/'results/regression_metrics/regression_score_receipt.json')
    base=js(root/BASE)
    prefix=js(root/'results/baseline/prefix_consistency.json')
    sources=js(root/'audit/visual_source_recovery.json')
    pred=js(root/'results/regression_q2_decisions/q2_prediction_seal.json')
    contract=js(root/'audit/q2_independent_contract_readback.json')
    identifiers=contract['source_identifiers']
    recovery=js(root/'results/regression_metrics/regression_recovery_receipt.json')
    metric,rows=table(root/GATES),table(root/SCORES)
    co=table(root/CONTACT)
    assert verify['status']==pred['status']==base['status']=='PASS' and len(rows)==verify['score_rows']
    assert len(metric)==verify['gate_summary_rows'] and len(rows)>=2026
    assert not verify['archive_candidate_masks_changed'] and not pred['supervision_loaded']
    lookup={(*series(row),row['policy']):row for row in metric}
    scope=sorted({series(row) for row in metric})
    primary=[r for r in rows if r['sequence']=='CONTACT' and r['method']=='V1']
    assert len(primary)==1013 and [int(r['frame_id']) for r in primary]==list(range(1013))
    comparison={p:lookup['CONTACT','nominal','V1',p] for p in ('Q0','Q1','Q-age','Q2','AllReject')}
    lead=comparison['Q2']
    bad_old=int(comparison['Q1']['bad_accepted'])
    bad_new=int(lead['bad_accepted'])
    ret_new=int(lead['good_accepted'])
    good=int(lead['good_candidates'])
    bad=int(lead['bad_candidates'])
    actual=[r for r in primary if r['physical_contact_at_exposure']=='True']
    assert len(actual)==13
    raw_co=js(root/'evidence/coobservation_summary.json')
    assert raw_co['per_method']['V1']['online_exposures']==14
    coidx={(r['sequence'],r['method'],r['policy'],r['scope']):r for r in co}
    ckey=lambda method,policy,scope:coidx['CONTACT',method,policy,scope]
    newc=ckey('V1','Q2','qualified_contact_sampled_coobs')
    oldc=ckey('V1','Q1','qualified_contact_sampled_coobs')
    status={'SOURCE_RECOVERY':'PASS','BASELINE_CAUSAL_REPLAY':'PASS',
        'FAILURE_MECHANISM_DIAGNOSIS':'OBSERVATION_MODEL_AND_Q1_SCOPE_LIMITS',
        'MINIMAL_CHANGE_IMPLEMENTED':'B_Q2_ONLY_FROZEN',
        'DEVELOPMENT_EVALUATION':'COMPLETE',
        'KNOWN_CONDITION_REGRESSION':'COMPLETE_KNOWN_ONLY',
        'CONTACT_COOBS_RECHECK':'ZERO_OFFLINE_QUALIFIED'}
    data=dict(task='SIM-VT-QUALITY-03',version=root.name,acceptance=status,
        baseline_exposures=base['exposures'],baseline_method_rows=base['method_rows'],
        sequence_branch_method_comparisons=len(scope),scored_method_rows=len(rows),
        exposure_occurrences=len(rows)//2,
        distinct_archived_rollouts=len(identifiers['rollouts']),
        archived_physical_source_groups=len(identifiers['physical_source_group_ids']),
        new_physical_source_groups=0,
        physical_trials_added=0,mujoco_steps_added=0,new_yolo_calls=0,new_render_calls=0,hardware_connections=0,
        new_independent_initializations=0,formal_m0_m6='HOLD',q2_changed_candidate_rasters=False,
        contact_methods={m:{p:{'gate_summary':lookup['CONTACT','nominal',m,p],
                               'qualified_coobs':ckey(m,p,'qualified_contact_sampled_coobs'),
                               'candidate_coobs':ckey(m,p,'current_vision_tactile_candidate')}
              for p in comparison} for m in ('V1','V2')},
        declared_input_root='versions; data references exclude large historical RGB-D from both archives',
        source_pack=path_ref(root,'audit/visual_source_recovery.json'),baseline=path_ref(root,BASE),
        q2_protocol=path_ref(root,'configs/minimal_change_protocol.json'),
        prediction_seal=path_ref(root,'results/regression_q2_decisions/q2_prediction_seal.json'),
        score=path_ref(root,'results/regression_metrics/regression_score_receipt.json'),
        independent_contract=path_ref(root,'audit/q2_independent_contract_readback.json'),
        gate_recovery=path_ref(root,'results/regression_metrics/regression_recovery_receipt.json'))
    json_out(root/'results/acceptance.json',data)
    r=['# SIM-VT-QUALITY-03 验收报告','',
      '## 四个问题','',
      '1. **持续失配如何形成。** 原跟踪从上一张预测掩码取局部点，再变换整个区域。稳定的背景和局部目标都可能给出一致的光流与深度。逐帧最近邻栅格化可抹去可累积的亚像素位移，重复栅格逐步偏离可见真值。第 341 帧在完整入画时已经失配，第 345 帧重新获得合法锚点后恢复。第 803 帧起持续低于 0.50，早于首次物理接触。该帧的 62 个内点中有 8 个在相邻两帧的真实可见目标之外。第 999 帧前后接近静止，连续使用过宽掩码比当帧像素变化更能解释其偏差。',
      '2. **证据指向原观测模型与 Q1 的适用范围。** 实测仿射和参考索引继续变化，复算可重建相同二值掩码。Q1 主要判断重新显露、掩码外支持与现有观测时效，未检验整张预测区域内各像素是否属于目标。缺少能复现的缓存、坐标变换或回退错误。裁切、旧锚点和局部模型的影响仍未通过受控对照分离。',
      f'3. **唯一改动是追加 Q2 外观支持检查。** 主序列 V1 的坏候选放行从 {bad_old}/{bad} 变为 {bad_new}/{bad}，合格保留从 {comparison["Q1"]["good_accepted"]}/{good} 变为 {ret_new}/{good}。Q2 的拒绝和未知都意味着该帧不输出可用视觉，候选掩码和原跟踪参考完全保留。',
      '4. **接触期合格共观测仍是 0。** 13 次接触采样的候选掩码都低于冻结 IoU 阈值。附加门只能改变是否交付候选，不能把坏掩码转换成合格掩码，也不能增加新曝光。',
      '', '## 源码恢复与因果回放','',
      f"TrackerSuite、Q1 Gate、原消费适配器、跟踪与质量配置按原 CONTACT 导入记录恢复原字节。从正式帧 0 顺序回放 {base['exposures']} 次曝光，{base['method_rows']} 条方法记录与原结果精确一致。掩码、候选拒绝提案和区域外支持的 6,078 项身份一致。独立回放至第 804 帧的 1,610 条前缀逐字节一致。完整回放离线耗时为 {base['replay_wall_seconds']:.3f} s，历史在线时延保留原值。",
      '', '## 主序列的质量权衡','',
      '| 门控 | 坏候选放行 | 放行中的坏候选占比 | 合格保留 | 合格硬拒绝 / 未知 | 合格硬拒绝 / 未知时长 s | 最长连续误放行 s |',
      '|---|---:|---:|---:|---:|---:|---:|']
    for name,v in comparison.items():
        r.append(f"| {name} | {v['bad_accepted']}/{v['bad_candidates']} | {pct(v,'bad_risk_given_accept')} | {v['good_accepted']}/{v['good_candidates']} | {v['good_rejected']} / {v['good_unknown']} | {num(v['good_rejected_duration_s'])} / {num(v['good_unknown_duration_s'])} | {num(v['longest_bad_accept_s'])} |")
    r.extend(['','上表展示 V1。每个方法、序列和支路使用同一门控前候选。未知单独计数。最长连续时长按真实曝光交付间隔左保持；原序列终点不向外延长。完整 V1/V2 表保留实际分母和所有拒绝、未知及恢复时间。',
            '', '## 已见条件下的分组回归','',
            '| 序列 / 支路 | 方法 | 合格 / 不合格 | 坏放行 Q1→Q2 | 合格保留 Q1→Q2 |',
            '|---|---|---:|---:|---:|'])
    for s in scope:
        q1,q2=lookup[(*s,'Q1')],lookup[(*s,'Q2')]
        b=int(q2['bad_candidates'])
        r.append(f"| {s[0]} / {s[1]} | {s[2]} | {q2['good_candidates']} / {b} | {q1['bad_accepted']}→{q2['bad_accepted']}{' / '+str(b) if b else '（分母 0）'} | {q1['good_accepted']}→{q2['good_accepted']} / {q2['good_candidates']} |")
    r.extend(['','主序列是已查看的开发数据，N1–N3 的原生与消息间断记录和两条历史序列属于已见条件。共 9 条输入支路、2,216 条曝光记录和 4,432 条方法评分，对应 6 条原始轨迹、3 个归档物理源组 ID。CONTACT 与 N1–N3 共享同一沉降父源组与初态。相邻帧、V1/V2 与同源派生支路不增加独立物理样本数。各组无正/负分母时比率留空。',
      '',
      'Q2 在主序列以外的各组接受结果与 Q1 一致。历史 view_contact_01 保留 27 次合格接触曝光与 1.780 s 的归档重放重叠。view_clip_01 的 6 次坏候选均沿用原 Q1 拒识，第 65 帧合法检测恢复输出。',
      '', '## 首次失配、恢复和接触期',''])
    for method in ('V1','V2'):
        base_rows=[r0 for r0 in rows if r0['sequence']=='CONTACT' and r0['method']==method]
        q=lookup['CONTACT','nominal',method,'Q2']
        hits=[r0 for r0 in base_rows if int(r0['frame_id'])>=803 and r0['q2_state']!='VALID']
        latefirst=hits[0] if hits else None
        first_bad=next(r0 for r0 in base_rows if r0['frame_id']=='803')
        delay=(float(latefirst['delivery_time_s'])-float(first_bad['delivery_time_s'])) if latefirst else None
        qualified=ckey(method,'Q2','qualified_contact_sampled_coobs')
        candidate=ckey(method,'Q2','current_vision_tactile_candidate')
        total2=candidate['duration_s']
        r.append(f"- {method} 初次失配段起于帧 {q['first_bad_frame']}，首次硬拒绝延迟 {num(q['first_reject_in_initial_bad_run_delay_s'])} s，首次停止放行延迟 {num(q['first_withheld_in_initial_bad_run_delay_s'])} s，下一次接受合格候选在帧 {q['recovered_accepted_good_frame'] or '—'}。帧 803 起持续失配段首次停止放行延迟 {num(delay)} s。Q2 合格接触共观测 {qualified['count_unique_exposures']} 帧，候选总时长 {num(total2)} s。")
    r.extend(['',
      'Q2 放行的四个残留坏候选全部来自第 341–344 帧。目标外观支持仍占多数，门控无法检出几何错位。第 345 帧的恢复来自归档检测新锚点。持续失配段第 803–1012 帧全部硬拒绝。Q2 在第 799–802 帧已硬拒绝当时仍合格的四次候选，属于可用观测损失。',
      '主序列第 620 帧为未知，第 621 帧依靠真实归档检测恢复。第 724–1012 帧持续无可用输出，包含 239 次硬拒绝及 50 次未知。包括各门与两种方法在内共记录 '+str(recovery['withheld_episodes'])+' 条停止输出记录和 '+str(recovery['resumed_episodes'])+' 条恢复记录。逐段原因及原时钟见恢复表。',
      '原 Q1 的 0.862 s 在线候选重叠包含 14 个不同的视觉来源，其中第 999 帧在接触前采集并延用。离线替换成 Q2 后这 14 个来源均未通过。实际触觉仍有 87 个有效非零交付样本，全部来自右侧。两组均为 0 次合格接触曝光，首末跨度无定义，最长连续重叠为 0 s。',
      '重新获得合法检测可以更新 Q2 外观参考。已有参考下，也可以在当前候选重新获得多数目标外观支持时恢复。触觉原时间戳与交付记录保持原值。本轮共观测变化是离线替换质量门后的对照。',
     '', '## 参数、缺项与停止','',
     'Q2 只读取当前 BGR 与当前候选掩码，以及最近一次实际交付检测掩码内和邻域的 Lab 统计。未将帧号、时间、接触、场景身份或真值作为特征。参数在比较前冻结。新锚点覆盖旧的外观参考。当前候选不更新参考。区域看起来像目标的判断仍可能受材质、光照、背景相似和错误锚点影响。完整投影比例缺失仍保留为空，图内掩码继续可评价。',
     '需要独立初始化和新物理条件才能评价外推性能。共观测仍缺接触期可靠的候选生成。所有新增试次、MuJoCo 步进、RGB-D 渲染、YOLO 调用和真实硬件连接均为 0。正式 M0–M6 保持 HOLD。',
     '',
     '| 验收项 | 结论 |','|---|---|'])
    r.extend(f'| {k} | {v} |' for k,v in status.items())
    with (root/'reports/SIM-VT-QUALITY-03_验收报告.md').open('x',encoding='utf-8') as f:f.write('\n'.join(r)+'\n')
    ledger={'baseline':path_ref(root,BASE),'candidate_source':path_ref(root,'source/region_support_q2.py'),
            'candidate_config':path_ref(root,'configs/q2_region_support.json'),'paired_scores':path_ref(root,SCORES),
            'policy_metrics':path_ref(root,GATES),
            'frozen_visual':[path_ref(root,'source_snapshot/frozen_visual/'+name) for name in
                           ('tracking_algorithms.py','quality_gate.py','tracking_frozen.json','quality_protocol.json','observation_pilot_vision.py','observation_vision.json')],
            'policy_columns':{'Q0':'q0_state','Q1':'q1_state','Q-age':'q_age_state','Q2':'q2_state','AllReject':'all_reject_state'},
            'group_columns':['sequence','observation_branch','method'],'metric_group_columns':['sequence','branch','method'],
            'policy_name_column':'policy','iou_column':'iou',
            'metric_columns':{'good':'good_candidates','bad':'bad_candidates','good_accept':'good_accepted','bad_accept':'bad_accepted'},
            'review_extras':['configs/minimal_change_protocol.json',
                             'results/baseline/prefix_consistency.json','results/diagnosis/pixel_quality_receipt.json',
                             'results/diagnosis/traced_subpixel_composition.json','results/diagnosis/traced_affine_supervision.json',
                             'results/regression_metrics/regression_coobservation.csv','results/regression_metrics/regression_score_receipt.json',
                             'results/regression_q2_decisions/q2_prediction_seal.json']}
    ledger['review_extras'].extend([
        'reports/P3_最小修改与材料缺项.md',
        'audit/P2_diagnosis_receipt.json','audit/q2_independent_contract_readback.json',
        'results/regression_metrics/regression_recovery_events.csv',
        'results/regression_metrics/regression_recovery_receipt.json',
        'figures/figure_manifest.json','figures/F01_manifest.json','figures/summary_figure_manifest.json',
        'figures/numerical_sources/F01_archived_mask_error_evidence.json',
    ])
    json_out(root/'audit/release_readback_inputs.json',ledger)
    entries = [
        ('parent_input', 'configs/parent_versions.json'),
        ('source_identity', 'audit/visual_source_recovery.json'),
        ('causal_replay', BASE),
        ('causal_prefix', 'results/baseline/prefix_consistency.json'),
        ('failure_mechanism', 'audit/P2_diagnosis_receipt.json'),
        ('frozen_change', 'configs/minimal_change_protocol.json'),
        ('sealed_prediction', 'results/regression_q2_decisions/q2_prediction_seal.json'),
        ('candidate_metrics', SCORES),
        ('gate_metrics', GATES),
        ('coobservation', CONTACT),
        ('recovery_events', 'results/regression_metrics/regression_recovery_events.csv'),
        ('scientific_contract_check', 'audit/q2_independent_contract_readback.json'),
        ('figure_lineage', 'figures/figure_manifest.json'),
        ('acceptance', 'results/acceptance.json'),
    ]
    json_out(root/'experiment_manifest.json', dict(task=data['task'], version=root.name,
             execution_scope='sealed-data offline causal replay and regression',
             records=[dict(role=role, **path_ref(root, file)) for role, file in entries]))
    json_out(root/'audit/stop_decision.json',dict(status='OFFLINE_STUDY_STOPPED',formal_m0_m6='HOLD',
            no_next_experiment_started=True,acceptance=path_ref(root,'results/acceptance.json')))
    print(json.dumps(dict(status=status,primary=comparison,contact_q2=newc,contact_q1=oldc),ensure_ascii=False,indent=2))


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--root',type=Path,required=True)
    a=p.parse_args()
    report(a.root.resolve(strict=True))
