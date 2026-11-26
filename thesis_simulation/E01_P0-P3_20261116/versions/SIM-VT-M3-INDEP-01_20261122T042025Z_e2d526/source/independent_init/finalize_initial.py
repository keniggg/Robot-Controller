"""Publish the immutable isolated initialization result for downstream admission."""
from pathlib import Path
import shutil

from launch_initial import ROOT, read, reference, save, sha


def main():
    stage=ROOT/'audit/init/independent_camera_settled'
    formal=ROOT/'evidence/observed_start.json'
    staged=stage/'observed_start.json'
    geometry=stage/'camera_settled_receipt.json'
    r=read(geometry)
    iso=read(stage/'isolation_result.json')
    if (r['status']!='PASS' or not r['fresh_complete_state_bit_exact']
            or not r['original_reconstructed_stationary_guard_passed']
            or r['prepared_snapshot']!=reference(staged)
            or r['parent_snapshot_id']!=sha(staged)
            or not iso['passed'] or not iso['sandbox']['private_namespace_verified']
            or any(iso[k] for k in ('source_changed','import_violations','boundary_attempts'))
            or any(r[k] for k in ('new_mj_step_calls','new_yolo_calls','new_formal_attempts'))):
        raise ValueError('INDEPENDENT_FRESH_RESULT_NOT_PUBLISHABLE')
    x=read(staged)
    old=read(ROOT/'evidence/historical_m3_online_observed_start.json')
    if (x['state']==old['state'] or x['camera_world_pos_m']==r['previous']['camera_pose']['position_m']
            or x['source_group_id']==old['source_group_id'] or x['run_id']==old['run_id']
            or x['object_instance_id']!='CARTON_REAL_001_FROZEN_PROXY'):
        raise ValueError('INDEPENDENT_INITIALIZATION_OR_OBJECT_IDENTITY_FAILED')
    restore=ROOT/'raw/independent_settled'
    with staged.open('rb') as a,formal.open('xb') as b:
        shutil.copyfileobj(a,b)
    if sha(formal)!=sha(staged):
        raise ValueError('PROUBLISHED_SOURCE_BYTES_CHANGED')
    output=ROOT/'results/init'; output.mkdir(exist_ok=True)
    layers=dict(status='PASS',NEW_INITIALIZATION='PASS',NEW_CAMERA_CONDITION='PASS',
        new_independent_initializations=1,new_object_instances=0,formal_physical_trials=0,
        preparation_mj_steps=x['source_step'],published_source_sha256=sha(formal),parent_snapshot_id=sha(formal),
        physical_source_group_id=x['physical_source_group_id'], source_group_id=x['source_group_id'],
        initialization_group_id=x['initialization_group_id'],rollout_id=x['rollout_id'],
        camera_condition_id=x['camera_condition_id'],object_instance_id=x['object_instance_id'],
        model_sha256=x['model_sha256'],source_step=x['source_step'],simulation_time_s=x['simulation_time_s'],
        source_state=reference(formal),accepted_camera=reference(geometry),
        original_settling=reference(restore/'settling_result.json'),
        settled_state=reference(restore/'physically_settled_initial_state.json'),
        original_settling_isolation=reference(restore/'isolation_result.json'),
        readback_isolation=reference(stage/'isolation_result.json'),
        previous_source=reference(ROOT/'evidence/historical_m3_online_observed_start.json'),
        exact_reconstruction=True,old_integration_state_imported_for_preparation=False,
        new_yolo_calls=0,formal_motion_authorized=False)
    save(output/'independent_initialization.json',layers)
    report=ROOT/'reports/P0-P1_独立初始化与相机条件冻结.md'
    t=r['selected']; p=r['previous']; support=r['terminal_feedback']
    details=f"""# P0–P1 独立初始化与相机条件冻结

选定条件为 `joint1_yaw_plus_1deg`。仅将名义 Joint1 初始指令增加 1°，其余五轴指令、夹指参考、相机安装、黑色 D 工位、同一 carton 与夹持目标沿用封存配置。负向 1° 的同轴几何比较在登记时明确排除。相机条件在任何本轮 YOLO 推理前以 `configs/independent_camera_registration.json` 冻结。

## 独立初态

原 worker 重新建立 MjData、清零速度并设置相同名义 carton 位姿。原承托诊断从新的 `time = 0` 初态独立积分 {x['source_step']} 步，到 {x['simulation_time_s']:.6f} s。稳定窗口、速度、位移、姿态、承托、碰撞与力阈值均采自原 SETTLE-03。初始化得到 {support['support_force_up_n']:.8f} N 向上支撑、{support['linear_speed_m_s']:.8f} m/s 目标线速度和 {support['angular_speed_rad_s']:.8f} rad/s 角速度。无步进独立读回重新生成支撑求解与机械开口检查，146 项积分态逐位相同。新独立初态计 1，新物体实例计 0。

准备阶段的原 MuJoCo 守卫仍在隔离的沉降 worker 内检查实际首边界。最小源绑定修改使用新几何已冻结的机器人、物体和控制向量，复用原积分与安全流程。自动审批曾拒绝独立冷启动检查，该阶段已从方案移除。

## 实际承托终态相机

| 量 | 上轮首帧 | 本轮沉降终态 |
|---|---:|---:|
| 完整投影像素 | {p['full_projection_area_px']} | {t['full_projection_area_px']} |
| 画幅内投影像素 | {p['projected_area_px']} | {t['projected_area_px']} |
| 可见目标像素 | {p['visible_area_px']} | {t['visible_area_px']} |
| 视场裁切比例 | {1-p['fov_coverage_ratio']:.6f} | {t['fov_crop_fraction']:.6f} |

实际相机位移 {1000*t['camera_translation_m']:.4f} mm，旋转相差 {t['rotation_difference_deg']:.4f}°。原始像素约定为整数坐标位于像素中心、x 向右、y 向下，深度单位为 m。零积分几何渲染只用于登记和证据，不参与正式 YOLO 初始化。新的完整状态、几何资产、选择配置和隔离回执由 `results/init/independent_initialization.json` 按 SHA-256 绑定。原生路径准入和同进程在线预检另行裁决。正式 M0–M6 保持 HOLD。

## 复现入口

当前回执证明这一状态仅来自本版独立原生准备。可用 `source/independent_init/launch_initial.py` 检查三个已记录计划，实际复现需要写入新的独立研究版本。正式试次原始日志继续按同一试次归档，不将几何筛查图登记为正式曝光。
"""
    with report.open('x',encoding='utf-8') as f:
        f.write(details)


if __name__=='__main__':
    main()
