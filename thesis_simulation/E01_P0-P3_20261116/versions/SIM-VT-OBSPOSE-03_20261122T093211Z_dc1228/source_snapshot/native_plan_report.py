"""Materialize a published report strictly from completed preparation and planning receipts."""
from pathlib import Path
import json
import hashlib
ROOT=Path(__file__).resolve().parents[1]
def r(name): return json.loads((ROOT/name).read_bytes())
def sha(name): return hashlib.sha256((ROOT/name).read_bytes()).hexdigest()
def main():
    settled=r('raw/independent_settled/settling_result.json')
    source=r('audit/init/independent_camera_settled/observed_start.json')
    restored=r('audit/init/independent_camera_settled/readback.json')
    native=r('plans/fcl_frozen_AB/route_summary.json')
    packet=r('plans/native_formal_reference.json')
    dense=r('plans/fcl_actual_references/reference_coverage.json')
    permit=r('plans/native_reference_admission.json')
    start=r('plans/fcl_frozen_AB/start_result.json')
    assert permit['passed'] and dense['passed'] and restored['passed'] and settled['passed']
    lines=['# OBSPOSE-03 实际初态、原生规划与连续碰撞核验','',
       '本轮独立复位后，在原 worker 中按原控制参考完成 %d 次 2 ms 重力沉降。第 %d 步起出现有效承托，第 %d 至 %d 步连续 %d 个采样满足原稳定判据。末态支持力 %.9f N，重力载荷 %.9f N，预备过程最大穿透 %.6f mm。'%(settled['steps'],settled['first_active_step'],settled['stable_window_step_start'],settled['stable_window_step_end'],settled['terminal_stable_samples'],restored['support_force_up_n'],settled['load_n'],1000*settled['maximum_penetration_m']),'',
       '源组 `%s`。在新数据对象中重建 %d 个积分状态量，逐位读回通过。积分状态 SHA-256 为 `%s`，本轮记录文件 SHA-256 为 `%s`。'%(source['source_group_id'],len(source['state']),source['integration_f64le_sha256'],sha('audit/init/independent_camera_settled/observed_start.json')),'',
       '碰撞模型使用测量安装相机 URDF 和原 SRDF，MoveIt %s、FCL %s。场景由新末态恢复，保留原固定安装契约以及独立 carton 工作台和目标。规划使用真实双指位置 %.12f / %.12f m，原有位置伺服参考始终为 %.3f / %.3f m。'%(start['moveit_version'],start['fcl_version'],*source['qpos'][6:8],*source['ctrl'][6:8]),'',
       '| 路径 | 原生规划时长 s | 原始路径稠密检查数 | 连续净距保守下界（世界 / 自碰）mm | 受限命令时长 s |',
       '|---|---:|---:|---:|---:|']
    for edge,name,key in zip(native['edges'],['实测起点 → A','A → 操作性 B'],['outbound','return']):
        leg=edge['bounded_linear_geodesics'][0]
        lines.append('| %s | %.9f | %d | %.6f / %.6f | %.3f |'%(name,edge['IPTP_duration_s'],edge['dense_postcheck_count'],leg['continuous_world_lower_m']*1000,leg['continuous_self_lower_m']*1000,packet['stage_intervals'][key]['scaled_duration_s']))
    lines+=['','采用 OBSPOSE-02 冻结的唯一 A 和操作性 B。各段原生规划均只有两个路径点。原五次插值保留两端零速度和零加速度，连续导数限幅后再按 2 ms 取样。源控制参考先保持 100 步，随后用原 0.500 s 桥接至当前实测机械臂位置。A、B 各含 667 个恒参考行。','',
      'FCL 逐行复核全部 %d 个时间索引，批次间的 %d 次端点重复只计一次。逐行世界、自碰最小净距为 %.6f / %.6f mm。利用全程多项式速度上界与关节链半径，将每半个采样周期内的表面位移限制在 %.6f mm；扣除该界、相对自碰的双倍位移和数值余量后，连续参考的净距下界为 %.6f / %.6f mm。'%(dense['rows'],dense['duplicated_chunk_boundary_refs'],1000*dense['world_min_m'],1000*dense['self_min_m'],1000*dense['half_step_point_position_upper_m'],1000*dense['continuous_world_lower_m'],1000*dense['continuous_self_lower_m']),'',
      '这项核验覆盖冻结参考和起点处双指实测位置。运行中实际关节、打开的夹指、机械臂和相机的接触及目标支撑，由正式 worker 的反馈守卫继续检查。给定参考文件时刻范围为 0 到 %.3f s；若每行各积分一次，对应 %.3f s。正式试次的实际运动和曝光计数以独立执行日志为准。'%(packet['duration_s'],dense['rows']*.002),'',
      '可复算依据包括 `raw/independent_settled/trajectory.jsonl`、`kinematics/current_support_source.json`、`plans/fcl_frozen_AB/route_summary.json`、`plans/native_formal_reference.json`、`plans/native_formal_reference.npz`、`plans/fcl_actual_references/reference_coverage.json` 和 `plans/native_reference_admission.json`。原生查询、碰撞配对、隔离回执和每批逐行反馈均在相应的 plans 子目录。']
    with (ROOT/'reports/新沉降与原生规划核验.md').open('x') as f: f.write('\n'.join(lines)+'\n')
if __name__=='__main__': main()

