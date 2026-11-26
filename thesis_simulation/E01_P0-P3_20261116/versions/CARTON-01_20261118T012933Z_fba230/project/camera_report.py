"""Read back the delivered camera raster, transforms and reproduction limits."""
import argparse
import json
import math
from pathlib import Path

import cv2
import numpy as np


def load(path):
    return json.loads(path.read_text())


def main(root):
    audit = load(root / 'results/carton_correspondence/camera_evidence.json')
    geometry = audit['geometry_common']
    k = geometry['rectified_canvas']
    width, height = k['width'], k['height']
    fov = [math.degrees(math.atan(c / f) + math.atan((dim - c) / f))
           for c, f, dim in [(k['cx'], k['fx'], width), (k['cy'], k['fy'], height)]]
    findings = []
    real_image = cv2.imread(str(root / 'models/carton/source_rgb_texture.png'))
    for attempt in ('carton_sim', 'carton_sim_v2', 'carton_sim_v3'):
        records = load(root / 'datasets' / attempt / 'index.json')
        sample = next(s for s in records if s['sample_id'] == 'B_static_A_texture')
        bsample = next(s for s in records if s['sample_id'] == 'E_recorded_B_texture')
        detail = []
        for row in (sample, bsample):
            diag = load(root / row['diagnostics_path'])
            mask = np.load(root / row['target_mask_path'], allow_pickle=False)
            depth = np.load(root / row['depth_path'], allow_pickle=False)
            selected = depth[mask]
            valid = selected[np.isfinite(selected) & (selected > .03) & (selected < 2)]
            detail.append(dict(view=row['view'], raster_shape=list(mask.shape),
                target_pixel_count=int(mask.sum()),
                axial_depth_at_corners_m=diag['predicted_axial_depth_m'],
                visible_depth_percentiles_m=np.percentile(valid,[5,50,95]).tolist() if valid.size else None,
                valid_fraction=float(valid.size/selected.size) if selected.size else None,
                corner_errors_px=diag['corner_reprojection_errors_px'],
                base_from_optical_translation_difference_m=diag['camera_tf_translation_difference_m'],
                base_from_optical_angle_difference_deg=diag['camera_tf_rotation_difference_deg'],
                diagnostics_path=row['diagnostics_path']))
        texture = None
        if sample['target_pixels']:
            mask = np.load(root / sample['target_mask_path'], allow_pickle=False)
            interior = cv2.erode(mask.astype('uint8'), np.ones((3,3), np.uint8)).astype(bool)
            source = real_image[interior][:, ::-1].astype(float)
            image = cv2.imread(str(root / sample['rgb_path']))[interior][:, ::-1].astype(float)
            correlations = [float(np.corrcoef(source[:,i], image[:,i])[0,1]) for i in range(3)]
            texture = dict(pixels=int(interior.sum()), channel_order='RGB',
                pearson_channels=correlations,
                mean_absolute_channel_difference=np.abs(source-image).mean(axis=0).tolist(),
                scope='in-sample same-pixel sanity check')
        findings.append(dict(attempt=attempt, views=detail, same_view_texture_check=texture))
    result = dict(actual_common_camera=geometry,
        field_of_view_from_rectified_K_deg=fov, results=findings,
        complete_scene_correspondence=False, absent_independent_handeye_ground_truth=True,
        data_scope='single physical scene, A/repeat/B 10 consecutive saved frames each')
    with (root/'results/carton_correspondence/static_camera_validation.json').open('x') as f:
        json.dump(result,f,ensure_ascii=False,indent=2,allow_nan=False)
    final = findings[-1]
    rows=[]
    for entry in final['views']:
        dmm=1000*entry['visible_depth_percentiles_m'][1]
        errors='／'.join(f'{e:.2f}' for e in entry['corner_errors_px'])
        rows.append(f"|{entry['view']}|{entry['target_pixel_count']}|{dmm:.2f}|{errors}|")
    with (root/'reports/CARTON-01_相机对应报告.md').open('x') as f:
        f.write(f"""# CARTON-01 相机对应

历史 SDK 原生深度画布 640×480，分析采用已对齐至彩色相机并矫正的 653×489 图像。仿真沿用矫正画布与内参，fx/fy 为 {k['fx']:.2f}/{k['fy']:.2f} px，cx/cy 为 {k['cx']:.2f}/{k['cy']:.2f} px。由矫正 K 推得横向及纵向视场约 {fov[0]:.2f}° × {fov[1]:.2f}°。相机序列、原始/矫正内参、逐帧时间、深度到彩色 SDK 变换及腕部 TF 见 results/carton_correspondence/camera_evidence.json 和原始 metadata。历史保留 30 帧原生 Z16，单场景的三个约 0.6 s 静止 burst。

历史深度比例尺为 {geometry['depth_scale_m_per_unit']:.10f} m/count。矫正深度有 307200 个来源支持像素，12117 个结构性无来源像素。有效深度比例在支持域内统计。MuJoCo 深度是理想相机轴向 float32 米值，背景值超出对照有效量程。

冻结 A 派生模型的 unknown_rgbd 安装。相机渲染轴通过 diag(1,−1,−1) 转为光学轴，记录视点设置六轴关节后执行 mj_forward，夹指按原 P2 范围显示为固定 50 mm 开口。A 首帧可见面确定物体初始位置，B 视点沿用相同世界坐标网格和 A 纹理。腕部变换与历史记录亚微米一致，来源共享运动学与既有手眼参数。历史记录标记 not_independently_verified、registration_verified=false。历史图像时间戳为主机读取结束时间，独立曝光时钟标定缺失。

|视点|理想顶面像素|可见面轴向深度中位数 mm|四个人工可见角点重投影残差 px|
|---|---:|---:|---|
{chr(10).join(rows)}

A 残差来自同源构造。B 的残差包含未核验的跨视点配准、静止物体假设、点选误差等影响。现有证据支持近似静态重投影，完整相机与对象位姿对应的动态门槛仍未达到。

三次静态输出见 results/carton_correspondence/static_camera_validation.json。v1 无目标光栅，v2 有光栅但纹理 V 方向错误，v3 纠正纹理采样。v3 的 A 纹理来自真实 A 首帧，同像素统计用于发现采样错误。
""")
    print(json.dumps({"views":final['views'],"texture_checks": [f['same_view_texture_check'] for f in findings]},ensure_ascii=False))


if __name__ == '__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('root',type=Path)
    root=parser.parse_args().root.resolve(strict=True)
    from storage_guard import verify
    verify(root)
    main(root)
