"""Report the fixed matching-pool and archived rigid-point evaluations."""
import argparse
import json
from pathlib import Path

from fixed_pool_motion import WORK
from regression_inputs import csv_rows, digest, json_obj, require


def fmt(n,places=5):
    return '—' if n is None else f'{n:.{places}f}'


def report(root):
    summary=json_obj(root/'results/fixed_pool_motion_summary.json')
    source=json_obj(root/'results/fixed_pool_motion_receipt.json')
    seal=json_obj(root/WORK/'fixed_prediction_seal.json')
    require(summary['status']==source['status']==seal['status']=='PASS','Missing fixed or diagnostic receipts')
    require(summary['independent_motion_geometry_blocker'] is None,'Independent geometry cannot support this report')
    for name,value in source['result_sha256'].items():
        require(digest(root/'results'/name)==value,'Fixed stage source changed '+name)
    records=list(csv_rows(root/'results/fixed_pool_motion_comparison.csv'))
    v2contact=[r for r in records if r['method']=='V2' and r['contact']=='True']
    require(len(v2contact)==13 and all(float(r['a0_postdepth_retained_fraction'])==1. for r in v2contact),
            'Expected contact baseline V2 no pixel removal must be verified')
    ss=summary['per_group']
    parts=['# P1–P4 原匹配池及刚体运动核查','',
      '本报告主比较以 MASK-PROP-01 的浮点累计传播为基线。范围为已见 CONTACT 归档序列，可见真值只在预测封存后读取。'
      '每种方法重算 849 对固定点池，另外 164 个合法检测帧复用原样候选。A0 两种方法共 1,698 次拟合、候选栅格和累计矩阵均与原记录匹配。',
      '','## 原拟合前数据流','',
      '前向状态、图像范围、反向状态及前后向误差先筛出真正进入相似仿射 RANSAC 的浮点点池。V2 的静态几何与密集深度验证发生在拟合之后。'
      '逐点深度相容字段是离线诊断，其中 V1 只记录原深度规则在这些点上的结果。该字段未添加到拟合守卫。',
      'A0/A1 对相同参考曝光、原累计矩阵和真实初始锚点做单步比较。两臂在每对上各一次重置同一原 OpenCV seed 13。A1 只取消任一端明确为 context 的点，'
      '未知票保留。两臂调用同一冻结原拟合器、空间跨度门、尺度门、累计栅格化以及各方法的后续检查。固定结果从不回灌给下一对。',
      '','## 上下文票与可见真值成员','',
      '| 每方法区间 | 预拟合点 | 删除 | 删除中的原内点 | 删除且两端都在可见目标内 | 删除且至少一端在目标外 | 保留两端 target | 保留含 unknown |',
      '|---|---:|---:|---:|---:|---:|---:|---:|']
    for window,name in [('pre_failure','940–963 原合格'),('residual_failure','964–1012 原不合格'),('contact','1000–1012 接触')]:
        g=ss['V1:'+window]
        require(g['prefit_scope']==ss['V2:'+window]['prefit_scope'],'Expected same prefit V1/V2 content')
        c=g['prefit_scope']
        true_target=g['vote_transition_counts'].get('target->target',0)
        values=(c['pool_points'],c['vetoed'],c['legacy_inliers_context_vetoed'],c['vetoed_inside_both_visible_gt'],
                c.get('vetoed_at_least_one_outside_visible_gt',0),true_target,c['kept']-true_target)
        parts.append(f"| {name} | {' | '.join(str(x) for x in values)} |")
    parts.extend(['',
      '坏区间 84 个上下文票命中均为原拟合内点，但其中仅 1 个点对有端点在可见目标之外。接触期所有 15 个被剔除点对的两端都在可见目标内，'
      '并通过原静态深度一致性判定。可见区域内外仅说明像素归属，无法单靠掩码确认它们对应同一个物理点。'
      '源点凸包面积中位数在坏区间由 2226.0 降至 2110.5 px²，接触期由 2579.0 降至 2469.0 px²。全序列每种方法 709 个池实际改变，'
      '其余 140 个拟合池保持原样。无参考、点数不足、拟合失败和回退在固定两臂均为 0。',
      '','## 固定匹配池效果','',
      '| 每方法区间 | 原 IoU 均值 | A1 IoU 均值 | 原 FP→A1 FP | 原 FN→A1 FN | 合格转移 |',
      '|---|---:|---:|---:|---:|---|'])
    for method in ('V1','V2'):
        for window in ('all','residual_failure','contact'):
            g=ss[f'{method}:{window}']
            px=g['fixed_pixel_errors']
            transitions='，'.join(f'{k} {v}' for k,v in g['transitions'].items())
            parts.append(f"| {method} {window} | {fmt(g['mean_a0_iou'])} | {fmt(g['mean_a1_iou'])} | "
                         f"{px['a0_total_fp']}→{px['a1_total_fp']} | {px['a0_total_fn']}→{px['a1_total_fn']} | {transitions} |")
    parts.extend(['',
      '固定变换层接触期没有一帧达到 0.50。首个接触曝光第 1000 帧，V1/V2 都由 20 点减到 18 点，源点凸包从 2128.5 减到 1887.0 px²。'
      'IoU 由 0.46298 微升至 0.46328，误覆盖增 5 px、漏覆盖减 5 px。该帧共同刚体点上的运动误差反而由 0.05032 增至 0.07619 px。',
      '','## 独立同一刚体点运动参考','',
      '每帧以原曝光 ID、积分步和模型哈希对账，捕获状态中同一步 15 个 qpos 与轨迹逐值相等。'
      '从冻结 XML 识别固定于目标 freejoint 的侧面盒体和单一目标骨骼驱动的印刷顶面。'
      '用原轴向米制深度、整数像素中心、光学坐标 x 向右、y 向下、z 向前与同曝光相机外参，对参考端四个相邻有效可见深度样本识别唯一平面。'
      '通过浮点端点射线在该平面求出物体局部材质点；用当前帧目标姿态和相机模型投影同一个材质点，复核当前可见掩码、同表面及深度。'
      '源及目的均要求四邻域支持；其余点保持 unavailable。面与深度核查使用预先冻结的 10 µm 和 20 µm，未用于盲估计或筛点。'
      '该量是当前仿真刚体在图内的同点投影误差，不是拟合残差、掩码中心位移或实机误差。',
      '',
      '| 每方法区间 | 共同固定评价点出现次数 | 原误差 px | 固定筛选误差 px | 同参考完整因果误差 px | 固定平均误差变好／变差／近似不变的帧数 |',
      '|---|---:|---:|---:|---:|---:|'])
    for window in ('all','pre_failure','residual_failure','contact'):
        g=ss['V1:'+window]
        fix,caus=g['fixed_same_3d_point_error'],g['causal_same_3d_point_error']
        fe=fix['common_support_weighted_mean_px']; ce=caus['common_support_weighted_mean_px']
        parts.append(f"| {window} | {fix['paired_eligible_point_occurrences']} | {fmt(fe['a0_mean_px'],6)} | "
            f"{fmt(fe['a1_mean_px'],6)} | {fmt(ce['causal_mean_px'],6)} | "
            f"{fix['frame_mean_error_improved']} / {fix['frame_mean_error_worsened']} / {fix['frame_mean_error_near_equal']} |")
    parts.extend(['',
      '匹配筛选的坏区间和接触期同点像素误差平均略低，但改变量小、逐帧有正有负，初次接触的一帧变差。'
      '只对具有相同参考曝光、双方运动有效且存在独立可见同点的点池进行因果配对。'
      '点数是同一条轨迹的点出现次数，V1/V2 及相关帧不增加独立物理样本数。',
      '','## 锚点覆盖、累计状态及漏覆盖','',
      '最后合法 YOLO 锚点为第 621 帧，真实可见 10996 px，检测覆盖其中 10239 px，召回 0.93116。'
      '在现有坏区间，累计相似变换尺度从约 1.3935 增至 1.4631；接触期约 1.4584–1.4631。观测支持排除简单的累计尺度逐渐缩小解释。'
      '尺度也随相机接近和视点改变而变化，不能只凭尺度判定漂移。与可见真值核查表明 V2 原接触候选没有任何当前深度裁减。',
      '',
      '| 每方法窗口 | 原总漏覆盖像素出现次数 | 可追溯到锚点同面，且锚点掩码已含 | 可追溯到锚点同面，且锚点掩码漏掉 | 无法确认对应 |',
      '|---|---:|---:|---:|---:|'])
    for window in ('pre_failure','residual_failure','contact'):
        a=ss['V1:'+window]['anchor_coverage_evaluation']
        parts.append(f"| {window} | {a['total_fn_px']} | {a['reprojected_visible_and_in_anchor_detector_px']} | "
            f"{a['reprojected_visible_and_absent_in_anchor_detector_px']} | {a['unresolved_px']} |")
    parts.extend(['',
      '已有材质点也会在后期丢失，另有一大部分在原锚点就没有被检测掩码覆盖。未确认的部分可能包含边界、先前遮挡或不同面，不能按标签强制区分。'
      '现有证据支持区分锚点覆盖与运动表示传播限制，余下失败缺少足够证据归到背景点。Q1/Q2 基于的区域证据仍需独立检验覆盖完整性。',
      '','## 复现与保留','',
      '先运行 source/fixed_pool_motion.py freeze 和 generate。完成固定预测 sealed receipt 后运行 score。完整及截断因果运行封存后，用 '
      'source/summarize_fixed_motion.py 重算窗口、锚点覆盖与同参考完整因果误差。两臂共享的拟合尾部来自 source_snapshot/motion_variant/tracker_motion_hook.py。',
      '固定池接入的第一次运行在首帧空池即停止，未进行拟合。修正读取分支后重新冻结，同一锚点继续按原样透传。'
      '旧回执、零条预测日志和报错保存于 audit/fixed_pool_empty_match_01 与 logs/fixed_pool_generate_empty_match_01.log。',
      '所有结果为 simulation-derived / offline replay。新增 MuJoCo 步进、渲染、YOLO、硬件、规划和训练均为 0。',''])
    with (root/'reports/P1-P4_固定匹配池与刚体运动证据.md').open('x',encoding='utf-8') as stream:
        stream.write('\n'.join(parts))


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--root',type=Path,required=True)
    report(p.parse_args().root.resolve(strict=True))
