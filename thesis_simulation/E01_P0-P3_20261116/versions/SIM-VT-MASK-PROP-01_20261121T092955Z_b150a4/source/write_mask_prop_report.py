"""Write acceptance and research report from scientific result receipts."""
import argparse
import csv
import hashlib
import json
from pathlib import Path


def j(root,name):
    return json.loads((root/name).read_bytes())


def records(root,name):
    with (root/name).open(encoding='utf-8-sig',newline='') as f:
        return list(csv.DictReader(f))


def save(path,data):
    with path.open('x',encoding='utf-8') as f:
        json.dump(data,f,ensure_ascii=False,indent=2,allow_nan=False)
        f.write('\n')


def ref(root,name):
    return dict(path=name,sha256=hashlib.sha256((root/name).read_bytes()).hexdigest())


def report(root):
    base=j(root,'results/baseline_reproduction.json')
    correct=j(root,'logs/transform_correctness.json')
    fixed=j(root,'results/fixed_transform_receipt.json')['methods']
    scoring=j(root,'results/scoring_receipt.json')
    chain=j(root,'results/causal_transform_contract_audit.json')
    prefix=j(root,'results/causal_candidate_prefix_check.json')
    figs=j(root,'figures/figure_manifest.json')
    rebuilt=j(root,'audit/figure_rebuild.json')
    assert base['status']==correct['status']==scoring['status']==chain['status']==prefix['status']=='PASS'
    assert figs['figure_count']==4 and 'PASS' in rebuilt['status']
    gates=records(root,'results/gate_metrics_by_sequence.csv')
    windows=records(root,'results/contact_interval_diagnostics.csv')
    trans=records(root,'results/original_good_bad_transition.csv')
    acceptance=dict(BASELINE_REPRODUCTION='PASS_EXACT_CAUSAL_REPLAY',
        TRANSFORM_AND_RESET_CORRECTNESS='PASS_DETERMINISTIC_AND_PREFIX',
        FIXED_TRANSFORM_MECHANISM_RESULT='IMPROVED_FULL_SEQUENCE_MIXED_IN_CONTACT',
        CAUSAL_CANDIDATE_RESULT='IMPROVED_ON_SEEN_CONTACT_ROLLOUT',
        CONTACT_QUALIFIED_COOBS_RESULT='ZERO_QUALIFIED_EXPOSURES',
        KNOWN_SEQUENCE_REGRESSION='COMPLETE_ARCHIVED_PIXEL_REPLAY',
        ARTIFACT_REPRODUCIBILITY='PASS_NUMERICAL_AND_FIGURE_REBUILD')
    verdict=dict(task='SIM-VT-MASK-PROP-01',version=root.name,acceptance=acceptance,
        formal_M0_M6='HOLD',new_activity={k:0 for k in ('physical_trials','mujoco_steps','rgbd_renders','yolo_calls',
            'network_training','planning','hardware_connections','physical_source_groups')},
        baseline=ref(root,'results/baseline_reproduction.json'),fixed=ref(root,'results/fixed_transform_receipt.json'),
        causal_prefix=ref(root,'results/causal_candidate_prefix_check.json'),scoring=ref(root,'results/scoring_receipt.json'),
        coobs=ref(root,'results/coobservation_summary.json'),figures=ref(root,'figures/figure_manifest.json'),
        history='original online qualified contact coobservation remains zero')
    save(root/'results/acceptance.json',verdict)
    lines=['# SIM-VT-MASK-PROP-01 总报告','',
        '完整因果跟踪保留原 799 个合格候选，165/214 个不合格候选跨过 IoU 0.50。13 次接触曝光的 IoU 全部略升，但仍低于门槛。冻结 Q1 和 Q2 都放行这 13 帧。按原时钟对账，合格视触觉共观测仍为 0。',
        '', '## 基线与干预','',
        f"冻结 Tracker、接收适配器、Q1、Q2 和配置均按实际执行字节收录。从第 0 帧复现 {base['exposures']:,} 次曝光、{base['method_rows']:,} 条方法记录，{base['comparison']['tracker_raster_pairs_exact']:,} 项栅格比对、全部离散状态和浮点诊断精确一致。Q2 新回放 {base['comparison']['q2_exact_rows']:,} 条记录完全相同。冻结环境使用 Python 3.8.10、OpenCV 4.13.0、NumPy 1.24.4。本次原跟踪和原 Q2 回放分别耗时 {base['offline_tracker_seconds']:.3f} s 和 {base['offline_q2_seconds']:.3f} s。",
        '本轮将前向相似仿射按实际参考 ID 串接，以 float64 保存锚点到当前的变换，并从已交付的检测锚点栅格化一次。OpenCV 保留最近邻插值和零边界，采用前向映射矩阵。候选继续用于下一帧选点，合法检测按原规则重置。变换失败沿用原失效语义清除状态。',
        '确定性检查覆盖小数平移、组合次序、锚点重置、参考断链和裁切。独立截断回放从帧 0 至 804 的 1,610 条逻辑记录、掩码哈希、Q1/Q2 状态和变换逐字节一致。各轨迹的跟踪与门控单独初始化。',
        '', '## 固定原变换的机制对照','',
        '| 方法 | 保留原合格 | 原坏变为合格 | 均值 IoU 变化 | 接触期 IoU 范围 |',
        '|---|---:|---:|---:|---:|']
    for method,data in fixed.items():
        g=data['all']; c=data['contact_1000_1012']['fixed_iou_range']
        lines.append(f"| {method} | {g['transitions']['good_to_good']}/799 | {g['transitions']['bad_to_good']}/214 | {g['mean_iou_delta']:+.5f} | {c[0]:.5f}–{c[1]:.5f} |")
    lines.extend(['',
        'V1 的 595 个未标记中途裁切风险的帧中，4 个原不合格帧全部跨过门槛，即第 341–344 帧。第 815 帧的 32 px 内区对照中，递推栅格质心位移为 (0, 0) px，单次栅格化约 (1.846, 2.993) px，浮点矩阵作用于初始质心约 (1.837, 3.003) px。浮点矩阵的数值用于说明栅格化，实际掩码准确性以独立可见真值评分。',
        'V1 共有 156 帧跨阈值，其中 152 帧同时存在历史裁切风险。逐值追踪重入的旧锚点像素，发现 171 个新像素出现次数来自此机制，其中 160 个与可见真值重合、11 个是误覆盖。其余改善的影响因素不能仅凭裁切风险标记判定。重投影使用的是锚点曾看到的区域。固定矩阵下接触期 V1 的 13 帧全部退化，V2 的 13 帧全部提高，依然低于门槛。',
        '固定 V2 使用相同的原深度支持校验。锚点重绘后的掩码在 506 帧被原阶段裁掉像素，固定 V2 结果涉及累计传播与深度历史。完整因果回放仍执行原 V2 当前深度与形态学约束，过滤后的掩码继续作下一帧参考。主序列无实际 V2 深度裁减，两个方法栅格一致。两条历史轨迹共出现 19 个 V2 裁减帧。',
        '', '## 完整因果回放和冻结质量门','',
        '在原日志可核对的 103 个相同参考对中，每种方法有 92 个仿射矩阵变化，89 个角点数变化。因果对照包含掩码变化对下一帧特征和运动估计的反馈。',
        '', '| 区段 | 方法 | 原 IoU 均值 | 固定 IoU 均值 | 因果 IoU 均值 | 新合格 |',
        '|---|---|---:|---:|---:|---:|'])
    for r in windows:
        v=[f"{float(r[c]):.4f}" for c in ('old_mean_iou','fixed_mean_iou','new_mean_iou')]
        lines.append(f"| {r['scope']} | {r['method']} | {' | '.join(v)} | {r['new_good']}/{r['exposures']} |")
    lines.extend(['','| 方法 | 原好保留／退化／消失 | 原坏转好／仍坏／消失 |','|---|---:|---:|'])
    for method in ('V1','V2'):
        k={(r['old_label'],r['new_label']):r['exposures'] for r in trans if r['sequence']=='CONTACT' and r['method']==method}
        lines.append(f"| {method} | {k['GOOD','GOOD']} / {k['GOOD','BAD']} / {k['GOOD','NO_CANDIDATE']} | {k['BAD','GOOD']} / {k['BAD','BAD']} / {k['BAD','NO_CANDIDATE']} |")
    lines.extend(['','| 传播和质量门（V1/V2 结果相同） | 坏候选放行 | 放行错误比例 | 合格保留 | 硬拒绝／未知或不确定 | 合格停发 | 最长误接受 s |',
                  '|---|---:|---:|---:|---:|---:|---:|'])
    for r in gates:
        if r['sequence']=='CONTACT' and r['method']=='V1':
            lines.append(f"| {r['policy']} | {r['bad_accept']}/{r['bad']} | {float(r['error_fraction_among_accepted']):.2%} | {r['good_accept']}/{r['good']} | {r['rejected']} / {int(r['unknown'])+int(r['uncertain'])} | {r['good_withheld']} | {float(r['longest_contiguous_bad_accept_s']):.3f} |")
    lines.extend(['',
        '原传播加 Q2 放行 4 个坏候选，新传播加冻结 Q2 放行全部 49 个残余坏候选。接触期新掩码的目标外观支持约 70.2%–70.3%，外观指标仍通过。冻结门的拒识结果随候选分布改变。',
        '', '## 接触期与时序','',
        '原接触期 IoU 为 0.44507–0.45151，因果 IoU 为 0.46298–0.46381。13 帧均被两个冻结门放行，合格候选、质量门放行的合格候选及合格共观测各为 0。首末合格曝光跨度为 null，最长连续时长为 0 s。0.862 s 候选重叠包括接触前第 999 帧的延用。原在线合格共观测的历史结论仍为零。',
        '在原决策网格按最后已交付曝光对齐。拒绝、未知、不刷新或过期时停止取用。按原样本 ID 连结触觉和交付记录，视觉与触觉诊断窗为 0.20 s 和 0.040 s。配对保存采样、交付、决策步和左保持区间。新处理的单调墙钟另记为离线进程时间。',
        '', '## 已见序列回归','',
        '| 序列 | 支路 | 方法 | 原合格数→新合格数 | Q2 合格放行变动 | Q2 坏放行变动 |',
        '|---|---|---|---:|---:|---:|'])
    ga={(r['sequence'],r['branch'],r['method'],r['policy']):r for r in gates}
    for key,old in ga.items():
        if key[0]=='CONTACT' or key[-1]!='original_Q2':
            continue
        new=ga[key[:-1]+('causal_Q2',)]
        lines.append(f"| {key[0]} | {key[1]} | {key[2]} | {old['good']}→{new['good']} | {old['good_accept']}→{new['good_accept']} | {old['bad_accept']}→{new['bad_accept']} |")
    lines.extend(['',
        '9 条支路均读取实际封存 RGB-D 和检测消息。2,216 次曝光记录、4,432 条方法输出对应 6 条原轨迹和 3 个物理源组 ID。CONTACT 与 N1–N3 共用一个沉降父组，原生与屏蔽支路共源。历史 TRACK 保留跳过事件注释帧后的原曝光编号。最初使用 CONTACT 连续号适配器的尝试被守卫拒绝，随后按历史 TRACK 调度语义复用冻结 Tracker 与质量门，保留失败记录。',
        '', '## 验收与停止','', '| 项目 | 结果 |','|---|---|'])
    lines.extend(f'| {key} | {value} |' for key,value in acceptance.items())
    lines.extend(['',
        '下一步优先进行运动估计的单项对照，分离背景匹配和局部变换模型误差，再评价 Q2 对新候选的拒识。现有改善来自已见数据，尚缺可靠的接触候选、未见物理源组和实际在线交付。',
        '新增物理试次、MuJoCo 积分、渲染、YOLO 调用、训练、规划和硬件连接均为 0。正式 M0–M6 保持 HOLD。',
        '', '## 证据入口','',
        '- 固定变换表与裁切拆分见 results/fixed_transform_comparison.csv 和 results/fixed_transform_boundary_effects_receipt.json。',
        '- 完整因果评分与转移见 results/causal_replay_per_frame.csv 和 results/original_good_bad_transition.csv。',
        '- 接触 13 帧与时序见 results/contact_13_frames_comparison.csv、results/coobservation_summary.json 和 results/coobs_archived_decision_intervals.csv。',
        '- 质量门统计、图件清单和重建记录见 results/gate_metrics_by_sequence.csv、figures/figure_manifest.json 和 audit/figure_rebuild.json。',''])
    with (root/'reports/SIM-VT-MASK-PROP-01_总报告.md').open('x',encoding='utf-8') as f:
        f.write('\n'.join(lines))
    names=[
        'audit/immutable_inputs.json','configs/parent_data_dependencies.json','configs/evaluation_protocol.json',
        'configs/causal_mask_prop_freeze.json','configs/legacy_observation_contract.json','logs/transform_correctness.json',
        'results/baseline_reproduction.json','results/fixed_transform_receipt.json','results/fixed_transform_comparison.csv',
        'results/fixed_transform_boundary_effects_receipt.json','results/fixed_transform_local_790_815.csv',
        'results/causal_candidate_prefix_check.json','results/causal_transform_contract_audit.json','results/scoring_receipt.json',
        'results/causal_replay_per_frame.csv','results/contact_13_frames_comparison.csv','results/gate_metrics_by_sequence.csv',
        'results/original_good_bad_transition.csv','results/coobservation_summary.json','results/acceptance.json',
        'source_snapshot/propagation_variant/tracker_raster_hook.patch','reports/SIM-VT-MASK-PROP-01_总报告.md',
        'figures/figure_manifest.json','audit/figure_rebuild.json']
    save(root/'experiment_manifest.json',dict(task=verdict['task'],version=root.name,input_scope='sealed offline',
         artifacts=[ref(root,name) for name in names],new_activities=verdict['new_activity']))


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--root',type=Path,required=True)
    report(p.parse_args().root.resolve(strict=True))
