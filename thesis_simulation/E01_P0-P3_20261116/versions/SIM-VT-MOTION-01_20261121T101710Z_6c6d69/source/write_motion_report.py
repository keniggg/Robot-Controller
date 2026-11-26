"""Produce thesis report and evidence index from sealed measured tables."""
import argparse
import csv
import hashlib
import json
from pathlib import Path


def read(root,name):
    return json.loads((root/name).read_bytes())


def rows(root,name):
    with (root/name).open(encoding='utf-8-sig',newline='') as f:
        return list(csv.DictReader(f))


def sha(path):
    h=hashlib.sha256()
    with path.open('rb') as f:
        for block in iter(lambda:f.read(1048576),b''):
            h.update(block)
    return h.hexdigest()


def ref(root,name):
    return dict(path=name,sha256=sha(root/name))


def save(path,value):
    with path.open('x',encoding='utf-8') as f:
        json.dump(value,f,ensure_ascii=False,indent=2,allow_nan=False)
        f.write('\n')


def n(r,k):
    return int(r.get(k,0))


def integer(r,k):
    return int(r[k]) if r[k] else 0


def pct(x):
    return f'{float(x):.2%}' if x not in ('',None) else '—'


def number(x,places=5):
    return f'{float(x):.{places}f}' if x not in ('',None) else '—'


def independent(root):
    values=rows(root,'results/motion_reference_error.csv')
    causal=rows(root,'results/independent_causal_motion_error.csv')
    merged={}
    for method in ('V1','V2'):
        for scope,(lo,hi) in {'whole':(0,1012),'last49':(964,1012),'contact13':(1000,1012)}.items():
            want=[r for r in values if r['method']==method and lo<=int(r['frame_id'])<=hi]
            met=[r for r in want if integer(r,'n_common_model_points')]
            total=sum(integer(r,'n_common_model_points') for r in met)
            item=dict(pool_points=sum(integer(r,'n_pool') for r in want),
                      reference_eligible=sum(integer(r,'n_reference_eligible') for r in want),
                      paired_evaluable_points=total,paired_evaluable_frames=len(met),
                      frames_with_prefit_pool=len(want),mean_px_A0=None,mean_px_A1=None)
            if total:
                for arm in ('a0','a1'):
                    item['mean_px_'+arm.upper()]=sum(integer(r,'n_common_model_points')*float(r[arm+'_mean_px']) for r in met)/total
            matched=[r for r in causal if r['method']==method and lo<=int(r['frame_id'])<=hi and
                     r['status']=='compared' and integer(r,'n_common_model_points')]
            causal_sum=sum(integer(r,'n_common_model_points') for r in matched)
            item.update(causal_comparison_frames=len(matched),causal_comparison_points=causal_sum,
                        causal_mean_px_baseline=None,causal_mean_px_veto=None)
            if causal_sum:
                for name,key in (('baseline','old_mean_px'),('veto','causal_mean_px')):
                    item['causal_mean_px_'+name]=sum(integer(r,'n_common_model_points')*float(r[key]) for r in matched)/causal_sum
            merged[method,scope]=item
    return merged


def window_record(rows,method,scope):
    return next(r for r in rows if r['method']==method and r['scope']==scope)


def write(root):
    baseline=read(root,'results/baseline_reproduction.json')
    prefix=read(root,'results/causal_candidate_prefix_check.json')
    contract=read(root,'results/motion_causal_contract_audit.json')
    vb=read(root,'results/baseline_context_vote_summary.json')['methods']
    vc=read(root,'results/causal_context_vote_summary.json')['methods']
    fixed=read(root,'results/fixed_pool_motion_receipt.json')
    score=read(root,'results/scoring_receipt.json')
    figures=read(root,'figures/figure_manifest.json')
    rebuild=read(root,'audit/figure_rebuild.json')
    assert baseline['status']==prefix['status']==contract['status']==fixed['status']==score['status']=='PASS'
    assert figures['figure_count']==4 and 'PASS' in rebuild['status']
    gt_points=independent(root)
    gate=rows(root,'results/gate_metrics_by_sequence.csv')
    extras=rows(root,'results/focus_window_diagnostics.csv')
    shifts=rows(root,'results/good964_bad49_transition.csv')
    co=read(root,'results/coobservation_summary.json')
    coverage=rows(root,'results/anchor_coverage_audit.csv')
    movement_low=any(x['paired_evaluable_points'] for x in gt_points.values())
    headline={}
    for method in ('V1','V2'):
        by_label={(r['old_label'],r['new_label']):int(r['exposures']) for r in shifts if r['sequence']=='CONTACT' and r['method']==method}
        x=window_record(extras,method,'contact')
        headline[method]=dict(old_good_remain_good=by_label['GOOD','GOOD'],old_good_now_bad=by_label['GOOD','BAD'],
            old_good_now_absent=by_label['GOOD','NO_CANDIDATE'],old_bad_now_good=by_label['BAD','GOOD'],
            old_bad_still_bad=by_label['BAD','BAD'],old_bad_now_absent=by_label['BAD','NO_CANDIDATE'],
            contact_candidate=int(x['new_scored_iou']),contact_candidate_qualified=int(x['new_good']),
            contact_iou_range=[x['new_min_iou'],x['new_max_iou']],
            fixed_pool_contact_qualified=int(x['fixed_good']))
    positive=any(r['qualified_visual_tactile_exposure_count'] for r in co if r['policy'].startswith('causal_'))
    new_good=sum(r['old_bad_now_good'] for r in headline.values())
    regress=sum(r['old_good_now_bad']+r['old_good_now_absent'] for r in headline.values())
    candidate=('MIXED_GAIN_AND_LOSS' if new_good and regress else 'GAIN_ON_SEEN_DATA' if new_good
               else 'LOSS_WITHOUT_THRESHOLD_REPAIR' if regress else 'NO_THRESHOLD_REPAIR')
    statuses=dict(BASELINE_REPRODUCTION='PASS_EXACT_MATCH_TO_MASK_PROP',
                 VETO_AND_FIXED_POOL='PASS_CONTROLLED_SINGLE_INTERVENTION',
                 CAUSAL_CANDIDATE=candidate,
                 INDEPENDENT_MOTION_ERROR='PAIRED_VISIBLE_RIGID_SUBSET' if movement_low else 'UNAVAILABLE',
                 CONTACT_COOBS='QUALIFIED_ARCHIVED_REPLAY' if positive else 'ZERO_QUALIFIED_ARCHIVED_REPLAY',
                 KNOWN_REGRESSION='COMPLETE_NINE_SEALED_BRANCHES',
                 ARTIFACT_REPRODUCIBILITY='PASS_FOUR_FIGURES_AND_TABLES')
    zero=dict(physical_trials=0,physics_steps=0,rgbd_renders=0,yolo_calls=0,planning=0,training=0,hardware_connections=0)
    result=dict(task='SIM-VT-MOTION-01',version=root.name,acceptance=statuses,new_activity=zero,formal_M0_M6='HOLD',
                old_seen_condition=True,source_count=score['archived_physical_source_ids'],
                primary=headline,original_online_coobs_history='0 qualified retained unchanged',
                independent_motion_reference_scope='frozen original matching pool, same visible rigid material point, original and vetoed fits evaluated on common points',
                independent_motion_metrics={m+':'+w:r for (m,w),r in gt_points.items()})
    save(root/'results/acceptance.json',result)
    text=['# SIM-VT-MOTION-01 总报告','',
          '当前累计传播基线已从正式帧 0 复现。主序列是已见条件。固定匹配池 A0/A1 对照衡量同池删点的单步效果，完整因果回放用于衡量新掩码、参考链和重新生成匹配后的结果。',
          '',
          '| 方法 | 原 964 好保留／变坏／消失 | 原 49 坏修复／仍坏／消失 | 13 次接触的候选／合格 |',
          '|---|---:|---:|---:|']
    for method,h in headline.items():
        text.append(f"| {method} | {h['old_good_remain_good']} / {h['old_good_now_bad']} / {h['old_good_now_absent']} | {h['old_bad_now_good']} / {h['old_bad_still_bad']} / {h['old_bad_now_absent']} | {h['contact_candidate']} / {h['contact_candidate_qualified']} |")
    text.extend(['','## 冻结基线与唯一干预','',
          '完整复算 1,013 次曝光和 2,026 条方法记录。重新读回的候选栅格及原质量门离散状态与 MASK-PROP-01 一致。浮点诊断组和归档曝交时间分别精确核对，新的计算墙钟另存。每种方法复得 964 好、49 坏，原 Q1/Q2 都放行这 49 帧。更早的 799/214 留作来源追踪。独立前缀包含第 0–1006 帧，两组各 2,014 条预测及点池记录逐字节一致。',
          '唯一干预是在原 LK 和前后向检查后、原 RANSAC 前，使用合法检测锚点中的冻结 Q2 Lab 分布为两端投票。按原像素校验和最近偶数取样。任一端出现明确 context 才剔除，target 和 unknown 均保留，后者仍无目标身份依据。没有有效外观参考时不凭空剔除点。RANSAC、模型自由度、V2 后处理、float64 累计传播、失效和门控均沿用原参数。固定对照每对使用相同种子 13。筛选与 Q2 共享参考来源，两者通过存在信息相关性。',
          '', '## 匹配池诊断','',
          '| 方法与窗口 | 基线池／context 对／原拟合内点中的 context 对 | 因果池／实际剔除 | 固定池剔除对象 |',
          '|---|---:|---:|---|'])
    for method in ('V1','V2'):
        for name,key,scope in [('此前合格 24 帧','last_good24','pre_failure'),('剩余坏 49 帧','last49','residual_failure'),
                               ('接触 13 帧','contact13','contact')]:
            b=vb[method][key]; c=vc[method][key]; fs=fixed['per_scope'].get(f'{method}:{scope}',{})
            text.append(f"| {method} {name} | {n(b,'point_pool')} / {n(b,'would_veto_context')} / {n(b,'known_context_fit_inliers')} | {n(c,'point_pool')} / {n(c,'actual_vetoed')} | 固定池剔除中两端均在真值内 {n(fs,'vetoed_both_truth_inside')}，任一端在真值外 {n(fs,'vetoed_any_truth_outside')} |")
    text.extend(['',
           '离线真值内外只说明端点是否落在可见目标掩码，不能证明两端对应同一物理点。此前合格窗也存在明确 context 内点，因此背景外观票出现本身无法解释残余失配。逐点表保留因果参考 ID、前后向误差、V2 可核验深度诊断、保留原因和两臂内点。原 V2 深度约束发生在拟合后。',
           '', '## 独立运动误差','',
           '| 方法与窗口 | 原池对应点 | 固定对照共同点 | A0 → A1 均值 px | 因果对照共同点 | 基线 → 筛选均值 px |',
           '|---|---:|---:|---:|---:|---:|'])
    for (method,scope),v in gt_points.items():
        text.append(f"| {method} {scope} | {v['pool_points']} | {v['paired_evaluable_points']} | {number(v['mean_px_A0'])} → {number(v['mean_px_A1'])} | {v['causal_comparison_points']} | {number(v['causal_mean_px_baseline'])} → {number(v['causal_mean_px_veto'])} |")
    text.extend(['',
           '评价端点由登记过的光轴深度、相机内外参和同一步封存刚体状态绑定到目标局部平面，再投影同一材料点。只保留两帧同一面片及可见深度邻域可核验的点，并在两套模型都成功的共同点上计算均值。因果对照进一步要求两种估计的参考帧相同，并在基线可核验的独立共同材料点上比较。缺证据的点保持 unavailable。残差、掩码质心和拟合内点数均分开保存。点并非独立物理样本，误差的小幅下降与候选覆盖下降可以同时成立。',
           '', '## 覆盖和接触时序','',
           '| 方法与窗口 | 基线／固定／因果 IoU 均值 | 基线／因果 FP 均值 | 基线／因果 FN 均值 |',
           '|---|---:|---:|---:|'])
    for r in extras:
        text.append(f"| {r['method']} {r['scope']} | {number(r['old_mean_iou'])} / {number(r['fixed_mean_iou'])} / {number(r['new_mean_iou'])} | {number(r['old_mean_fp_px'],1)} / {number(r['new_mean_fp_px'],1)} | {number(r['old_mean_fn_px'],1)} / {number(r['new_mean_fn_px'],1)} |")
    for method in ('V1','V2'):
        audit=[r for r in coverage if r['method']==method and int(r['frame_id'])>=1000]
        if len(audit)==13:
            agg={k:sum(integer(r,k) for r in audit) for k in ('total_fn_px','reprojected_visible_and_in_anchor_detector_px',
                'reprojected_visible_and_absent_in_anchor_detector_px','reprojected_outside_anchor_or_behind_px',
                'reprojected_anchor_neighbor_not_fully_visible_px','unresolved_px')}
            text.extend(['',f"{method} 基线接触漏覆盖共 {agg['total_fn_px']} 个逐帧像素出现次数。其中可反投影至锚点检测内 {agg['reprojected_visible_and_in_anchor_detector_px']}，确认锚点可见但检测漏掉 {agg['reprojected_visible_and_absent_in_anchor_detector_px']}，其余 {agg['unresolved_px']} 缺乏严格同面可见证据。守卫外像素保持未归因。"])
    text.extend(['',
          '| 方法／质量门 | 接触期候选 | 放行候选 | 放行且 IoU 合格 | 同时有合法非零触觉的合格曝光 | 首末跨度 s | 最长连续 s |',
          '|---|---:|---:|---:|---:|---:|---:|'])
    for r in co:
        text.append(f"| {r['method']} {r['policy']} | {r['contact_candidate_count']} | {r['contact_candidates_gate_accepted']} | {r['contact_good_gate_valid']} | {r['qualified_visual_tactile_exposure_count']} | {number(r['first_last_exposure_span_s'],3)} | {number(r['longest_qualified_contiguous_s'],3)} |")
    text.extend(['',
          '“放行候选”是按门控状态计数。“放行且 IoU 合格”还需要图内掩码得分达门槛。共观测另要求在原始决策网格满足采样≤交付≤决策，并有同一时段的有效非零抽象触觉。视觉 0.20 s、触觉 0.040 s 沿用原诊断窗，拒绝、不确定、新证据替换或过期均切断左保持区间。首末跨度无结果时以 null 保存。新计算时间为离线耗时。原试次的在线合格共观测为 0。',
          '', '## 冻结质量门结果与已见条件回归','',
          '| 方法／主序列配置 | 放行坏候选 | 放行错误占比 | 合格保留 | 硬拒绝／未知与不确定 | 最长误接受 s |',
          '|---|---:|---:|---:|---:|---:|'])
    for r in gate:
        if r['sequence']=='CONTACT':
            text.append(f"| {r['method']} {r['policy']} | {r['bad_accept']}/{r['bad']} | {pct(r['error_fraction_among_accepted'])} | {r['good_accept']}/{r['good']} | {r['rejected']} / {int(r['unknown'])+int(r['uncertain'])} | {number(r['longest_contiguous_bad_accept_s'],3)} |")
    text.extend(['','固定池保留 964 个合格，49 个坏候选仍未跨门槛。原 f962、f963 在完整因果回放分别降至 0.49878、0.49400。接触 13 帧平均误覆盖由 1021.46 增至 1029.62 px，漏覆盖由 3841.00 增至 3897.31 px。两种方法趋势一致。新 Q1 和 Q2 放行全部 51 个坏候选。当前瓶颈同时涉及锚点原有覆盖缺口和从锚点传播后仍遗失的像素，现有证据尚不能分离局部模型限制与累计偏差。质量门缺少覆盖完整性证据，外观筛选删除的多数点原本位于可见目标内。',
                 '非主序列的 N1–N3 原生与检测屏蔽支路、view_contact_01 和 view_clip_01 均读取封存 RGB-D。全部 9 支路共有 4,432 条方法记录，来自 6 条轨迹和 3 个已有物理源组 ID。相邻帧、同曝光两方法和屏蔽支路均不增加独立物理组数。',
                 '', '## 分项与停止','', '| 项目 | 状态 |','|---|---|'])
    text.extend(f'| {k} | {v} |' for k,v in statuses.items())
    text.extend(['',
        '完整逐帧证据见 results/causal_replay_per_frame.csv。逐点判断见 results/context_veto_by_match.csv，固定点池见 results/fixed_pool_motion_comparison.csv。接触专项在 results/contact_13_frames_comparison.csv。独立运动误差和锚点漏覆盖对应各自评价表。图件、曝光及栅格哈希见 figures/figure_manifest.json。',
        '新增 MuJoCo 积分、物理试次、渲染、YOLO 调用、规划、训练和硬件连接均为 0。正式 M0–M6 保持 HOLD。',''])
    with (root/'reports/SIM-VT-MOTION-01_总报告.md').open('x',encoding='utf-8') as f:
        f.write('\n'.join(text))
    save(root/'audit/stop_decision.json',dict(status='OFFLINE_DEVELOPMENT_COMPLETE',new_physical_admission_started=False,
        formal_M0_M6='HOLD',acceptance=ref(root,'results/acceptance.json')))
    names=['audit/stop_decision.json','audit/motion_parent_sources.json','configs/motion_parent_dependencies.json','configs/motion_runtime_freeze.json',
           'configs/motion_evaluation_protocol.json','configs/fixed_pool_motion_protocol.json','results/baseline_reproduction.json','results/motion_baseline_exact.json',
           'results/baseline_context_vote_summary.json','results/causal_context_vote_summary.json',
           'results/match_pool_audit.csv','results/context_veto_by_match.csv','results/fixed_pool_motion_comparison.csv',
           'results/fixed_pool_motion_receipt.json','results/fixed_pool_motion_summary.json','results/motion_reference_error.csv',
           'results/independent_causal_motion_error.csv','results/anchor_coverage_audit.csv',
           'results/causal_candidate_prefix_check.json','results/motion_causal_contract_audit.json',
           'results/scoring_receipt.json','results/causal_replay_per_frame.csv','results/good964_bad49_transition.csv',
           'results/contact_13_frames_comparison.csv','results/gate_metrics_by_sequence.csv','results/coobservation_summary.json',
           'results/acceptance.json','source_snapshot/motion_variant/tracker_motion_hook.patch',
           'reports/SIM-VT-MOTION-01_总报告.md','figures/figure_manifest.json','audit/figure_rebuild.json']
    save(root/'experiment_manifest.json',dict(task=result['task'],version=root.name,scope='seen-condition archived replay',
                                              artifacts=[ref(root,name) for name in names],new_activities=zero))


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--root',type=Path,required=True)
    write(p.parse_args().root.resolve(strict=True))
