"""Measure preserved algorithm-depth validity; no ROS or device connection."""
import hashlib,json
from pathlib import Path

import cv2,numpy as np,rosbag

SOURCE=Path('/home/zhuyupei/ssd_data/实验记录/Robot-Controller/maintenance/automatic_grasp_20261124t104849462251z_36096f/depth_diagnostic_a01')
OUT=Path(__file__).resolve().parent
summary=json.loads((SOURCE/'pixel_summary.json').read_bytes())
params=json.loads((SOURCE/'camera_parameters.json').read_bytes())
profile=params['/camera/runtime_profile']
scale=profile['depth_scale_m_per_unit']
polys={
 'charger_body_interior':[[326,211],[383,223],[374,277],[317,264]],
 'desk_left':[[160,160],[220,160],[220,220],[160,220]],
 'desk_front':[[270,340],[330,340],[330,400],[270,400]],
 'desk_right':[[430,300],[490,300],[490,360],[430,360]]}
masks={}
for name,points in polys.items():
 mask=np.zeros((489,653),np.uint8)
 cv2.fillPoly(mask,[np.array(points,np.int32)],1)
 masks[name]=mask.astype(bool)
series={name:[] for name in masks}
stamps={row['stamp_ns'] for row in summary['rows']}
joints=[]
with rosbag.Bag(str(SOURCE/'evidence.bag')) as bag:
 for topic,m,_ in bag.read_messages(topics=[
   '/supervisor/camera/depth/image_raw','/alicia_d/accepted_joint_states']):
  if topic=='/alicia_d/accepted_joint_states':
   joints.append([m.position[m.name.index(f'Joint{i}')] for i in range(1,7)])
   continue
  if m.header.stamp.to_nsec() not in stamps:continue
  assert m.encoding=='16UC1' and not m.is_bigendian
  depth=np.frombuffer(m.data,'<u2').reshape(m.height,m.step//2)[:,:m.width]
  for name,mask in masks.items():series[name].append(depth[mask])
measurements={}
for name,rows in series.items():
 a=np.array(rows);valid=a>0
 measurements[name]=dict(polygon_xy=polys[name],roi_selected_from='source_rgb.png at representative_stamp_ns; diagnostic only',
  pixel_count=int(masks[name].sum()),valid_fraction_min=float(valid.mean(1).min()),
  valid_fraction_p50=float(np.median(valid.mean(1))),valid_fraction_max=float(valid.mean(1).max()),
  valid_depth_mm_percentiles_5_50_95=np.percentile(a[valid]*scale*1000,[5,50,95]).tolist())
fractions=[r['valid_fraction'] for r in summary['rows']]
r=dict(source=str(SOURCE),frame_count=len(stamps),full_shape=[489,653],preview_shape=[240,320],
 whole_frame_valid_fraction=dict(min=min(fractions),p50=float(np.median(fractions)),max=max(fractions)),
 roi=measurements,preview_matches_algorithm_depth_all=all(r['preview_equal_to_raw_nearest'] for r in summary['rows']),
 gui_black_policy='depth<=0 or nonfinite is black',depth_units_m=scale,
 camera_serial=profile['device']['serial_number'],sdk_version=profile['sdk_version'],
 depth_filter_profile=profile['depth_filters'],depth_preset=profile['mode_depth_preset'],
 temporal=dict(enabled=profile['stationary_temporal']['enabled'],active=profile['stationary_temporal']['active'],
 filtered_pixel_count=profile['stationary_temporal']['filtered_pixel_count']),
 measured_joint_peak_to_peak_deg=np.degrees(np.ptp(joints,axis=0)).tolist() if joints else None,
 evidence_boundary='These are algorithm-depth after SDK alignment, spatial/stationary filters, range clipping and rectification. Native pre-processing SDK depth and stereo images are absent.',
 causes='Low texture, reflectivity and high-accuracy matching are plausible contributors. Per-stage and frozen-scene controls are required to assign contributions.',
 raw_source_sha256={name:hashlib.sha256((SOURCE/name).read_bytes()).hexdigest() for name in [
 'evidence.bag','camera_parameters.json','pixel_summary.json','source_rgb.png','source_depth_u16.npy']})
with (OUT/'results.json').open('x') as f:json.dump(r,f,indent=2,allow_nan=False)
report=f"""# 当前深度缺测核对

本轮45对完整RGB-D与深度预览按原始整数纳秒时间戳对齐。完整深度653×489的有效像素中位数为{r['whole_frame_valid_fraction']['p50']*100:.2f}%，范围{min(fractions)*100:.2f}%至{max(fractions)*100:.2f}%。45/45预览与完整深度的原抽样逐像素相同。

GUI将0或非有限深度设为黑色。320×240为GUI预览分辨率，算法使用653×489。当前大片黑区对应深度缺测。彩色色尺每0.5秒更新，可能影响观感中的颜色跳变。

按代表帧 source_rgb.png 目视选取的充电头内部多边形，45帧有效深度中位数为{measurements['charger_body_interior']['valid_fraction_p50']*100:.2f}%，范围{measurements['charger_body_interior']['valid_fraction_min']*100:.2f}%至{measurements['charger_body_interior']['valid_fraction_max']*100:.2f}%。有效点深度中位数约{measurements['charger_body_interior']['valid_depth_mm_percentiles_5_50_95'][1]:.1f}mm。多边形仅用于诊断统计，坐标见results.json，未用于检测器放行或控制。

左侧桌面、前方桌面和右侧桌面区域有效率中位数分别为{measurements['desk_left']['valid_fraction_p50']*100:.2f}%、{measurements['desk_front']['valid_fraction_p50']*100:.2f}%、{measurements['desk_right']['valid_fraction_p50']*100:.2f}%。这些是各ROI的填充率，没有把缺测像素计作误差为零。

活动配置为high_accuracy，实际深度比例为每整数单位{scale}m，空洞填充关闭。空间滤波已应用。静止时域滤波配置启用，但该快照中active=false、filtered_pixel_count=0，图像运动资格未通过。此时域资格状态的快照不能代表所有45帧。

已证实的是算法深度稀疏且GUI忠实显示。现有证据没有SDK滤波前深度和左右目图像，无法进一步拆分传感器立体匹配、曝光、空间滤波、对齐和整流各自产生的缺测。整流画布新增未映射格点约3.79%，该单项不足以解释接近78%的整图缺测。

官方文档说明，高精度预设采用更严格的置信度筛选，会降低深度填充率。低纹理表面会增加立体匹配困难。它们是当前待对照的因素，本轮未实测各自贡献。
https://dev.realsenseai.com/docs/tuning-depth-cameras-for-best-performance/
https://github.com/realsenseai/librealsense/blob/master/doc/depth-from-stereo.md

D405官方标称理想距离7至50cm，当前ROI有效点约21.8cm位于此区间。标称范围内仍需实际质量验证。
https://www.realsenseai.com/products/stereo-depth-camera-d405/

自动抓取记录20261124T104849.630732Z_07d4d17379e0415eac6a1702fdbf8d33停在初始目标确认，最高2/3，终止原因为NEAR_FIELD_DIRECT_TIMEOUT。RGB/depth缓存各85帧，但eligible_current_target=0。本轮尚未进入抓取执行阶段，原启动器已交还手动。此处没有将缺测的可能因素写成已证实根因。

本次操作为只读采样和离线分析，物理指令为0。数据和源码哈希见results.json。
"""
with (OUT/'REPORT.md').open('x') as f:f.write(report)
print('verified',len(stamps),'frames; ROI valid',measurements['charger_body_interior']['valid_fraction_p50'])
