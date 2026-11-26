"""Generate the visibility and spatial matching readout from the frozen tables."""
import csv
from pathlib import Path
D=Path(__file__).resolve().parents[1]
def table(p):
    with (D/p).open(encoding='utf-8-sig',newline='') as f:return list(csv.DictReader(f))
def main():
    rows=table('detection_score_vs_visibility.csv');ref=rows[:4];late=rows[4:];contacts=rows[-13:]
    coeff={r['metric']:float(r['spearman_rho']) for r in table('results/visibility/descriptive_associations.csv') if r['subset']=='all' and r['spearman_rho']}
    def span(k,rs,fmt='.3f'):
        a=[float(r[k]) for r in rs];return format(min(a),fmt)+'–'+format(max(a),fmt)
    lines=['# 腕部目标可见性、尺度与候选位置','',
      '24 个不同曝光来自 1 个物理源，全部完成 RGB-D 解码和身份核验。以下位置匹配及颜色统计在本轮检测输出封存后计算。',
      '',
      '| 曝光 | 原 YOLO 状态 | 可见像素 | 可见框宽×高 px | 完整投影入画率 | 全图最高分 | 该框与目标框 IoU | 目标框匹配候选的最高分 |',
      '|---|---|---:|---:|---:|---:|---:|---:|']
    for r in rows[:5]+[contacts[0],contacts[-1]]:
        lines.append(f"| f{r['frame_id']} | {r['original_result']} | {r['visible_pixels']} | {r['visible_bbox_w_px']}×{r['visible_bbox_h_px']} | {float(r['in_frame_full_projection_fraction']):.1%} | {float(r['max_carton_score']):.5g} | {float(r['max_score_box_iou']):.3f} | {float(r['best_matching_score']):.5g} |")
    lines+=['','f304 历史上未调度检测，曾取得跟踪更新。本轮在同一曝光独立运行冻结 YOLO，产生合格预测掩码。四个参照的本轮实例掩码与独立可见轮廓 IoU 为 '+span('accepted_instance_mask_iou',ref)+'。',
        '',
        '## 分母和空间口径','',
        '完整投影入画率取已封存的盒体与印刷顶面投影包络，在原相机画幅内、外连续面积之比按“画内面积／整幅投影面积”计算。frame_manifest 同时列出父栅格器的入画估计。图内可见像素来自独立保存的原始场景目标可见掩码。无遮挡图内投影减去当前可见掩码的像素另计实体遮挡，遮挡体身份沿用父栅格的最近表面分类。裁切方向由投影外接框越过画幅边界的位置计算。',
        '',
        '可见目标框使用原图像素栅格的左上角和右、下排他边界。将逐格解码框按原预处理逆变换还原至原图，与此可见框作框 IoU。另报 IoU ≥ 0.50 的框中最高类分数。这是评价阶段的空间重合诊断；低分框保持原接收状态，空间重合不赋予其语义身份。',
        '',
        '在可见掩码上计算有效深度点，要求支持域内深度有限且在 0.03–2.0 m 内。表中同时给出“有效／可见像素”和“有效／可见支持像素”。实际预测掩码的深度比例沿用原检测封装，无掩码时该列为空。颜色采用 sRGB 三通道值及 OpenCV 浮点 CIELAB，逐通道记录均值和标准差。局部背景取可见掩码外的欧氏环带，跳过 2 px 边界，环宽 ceil(√可见面积 / 8)，排除无遮挡目标投影。颜色距离为目标与该环平均 Lab 的欧氏距离。',
        '',
        '## 逐段证据','',
        f"1. 四个参照的最高分框均与可见目标框重叠，框 IoU 为 {span('max_score_box_iou',ref)}。后期 20 帧的最高分框与可见目标框 IoU 全部为零。尽管各帧存在 {span('boxes_iou_ge_half',late,'.0f')} 个与可见目标框空间重合的解码框，其每帧最高分类分数仅为 {span('best_matching_score',late,'.4g')}。后期全图任意位置最高分为 {span('max_carton_score',late,'.4g')}。",
        f"2. 后期画幅底边均裁切目标，完整投影入画率为 {span('in_frame_full_projection_fraction',late,'.2%')}，目标仍占 {span('visible_pixels',late,'.0f')} 个可见像素。接触段的可见框宽 {span('visible_bbox_w_px',contacts,'.0f')} px、高 80 px，所见片段的宽高比为 {span('visible_bbox_aspect',contacts,'.3f')}。靠画幅边缘的局部目标与完整形状尺度不能互换。f411 的可见面积为 6,079 px，分数 0.9052，面积小于接触期。仅用目标像素数量不足以解释接触期漏检。",
        f"3. 后期在画幅内有 {span('occluded_in_frame_pixels',late,'.0f')} 个投影像素被遮挡，均归于支撑面。夹指和机械臂的遮挡归因计数均为 0。全 24 帧的目标深度在可见区域内的有效率均为 100%。后期已观察到的主要几何损失发生在画幅边界。",
        f"4. 四参照的目标与局部背景平均 Lab 距离为 {span('mean_colour_distance_Lab',ref,'.2f')}，后期为 {span('mean_colour_distance_Lab',late,'.2f')}。相对局部背景的平均色差随构型减小。颜色取自每帧对应的可见区域与环带，可见表面组成也发生了变化。",
        f"5. 在这批指定曝光内，全图最高分对可见像素、可见框宽、高、完整投影入画率的 Spearman 秩相关分别为 {coeff['visible_pixels']:.3f}、{coeff['visible_bbox_w_px']:.3f}、{coeff['visible_bbox_h_px']:.3f}、{coeff['in_frame_full_projection_fraction']:.3f}。单源、相邻帧、高度重复的晚期视图和事先指定的正负样本限制了这些描述性统计的解释。20 个后期最高分来自目标之外，另表保留每帧目标位置内匹配候选的分数。",
        '',
        '画幅底部裁切、可见形状、颜色背景和相机相对位姿共同变化。本次配对观察不能量化每个因素单独造成的分数下降。'
    ]
    text='\n'.join(lines).replace('在原相机画幅内、外连续面积之比按','在原相机画幅上的几何覆盖率按')
    (D/'reports/可见性与候选.md').write_text(text+'\n',encoding='utf-8')
if __name__=='__main__':main()
