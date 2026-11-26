"""Export nominal visibility and checked surface clearances with explicit reference frames."""
from pathlib import Path
import csv
import numpy as np
from pose_search import D,read

def main():
    ab=read(D/'candidate_poses/shortlist.json');meta=read(D/'geometry/pose_geometry_inputs.json')
    cert=read(D/'geometry/source_endpoint_crosscheck.json')
    poses=[ab['original_A'],ab['original_B'],*ab['candidates']]
    with (D/'geometry/selected_finger_distances.csv').open() as f:vv=list(csv.DictReader(f))
    a0=np.array(ab['original_A']['q_rad']);tab=[]
    for p in poses:
        n=p['name'];o=p['optics'];v=p['vs_old_A'];t=p['vs_old_B'];q=np.array(p['q_rad'])
        dist={(r['finger'],r['scene_geom']):1000*float(r['clearance_m']) for r in vv if r['pose_id']==n}
        tab.append(dict(pose_id=n,sample_index=p['sample_index'],fov_ratio=o['fov_ratio'],range_mm=1000*o['range_m'],axial_mm=o['axial_m']*1000,camera_center_offset_from_A_mm=v['optical_center_offset_m']*1000,working_distance_delta_from_A_mm=v['range_delta_mm'],camera_rotation_from_A_deg=v['camera_rotation_deg'],target_view_from_A_deg=v['target_view_deg'],complete_proj_area_px2=o['full_area_px2'],in_frame_proj_area_px2=o['in_frame_area_px2'],complete_area_ratio_A=v['full_area_ratio'],center_x_delta_A_px=v['horizontal_shift_px'],max_abs_dq_A_rad=max(abs(q-a0)),q_l2_A_rad=np.linalg.norm(q-a0),closest_arm_joint_limit_rad=min(p['joint_headroom_rad']),strict_replacement_of_A=v['strict'],B_minus_candidate_working_distance_mm=-t['range_delta_mm'],relative_camera_rotation_B_deg=t['camera_rotation_deg'],target_view_B_deg=t['target_view_deg'],L7_box_mm=dist['Link7','target_obb'],L8_box_mm=dist['Link8','target_obb'],L7_table_mm=dist['Link7','carton_work_support_geom'],L8_table_mm=dist['Link8','carton_work_support_geom'],min_four_pair_mm=min(dist.values()),unexpected_static_contacts=len(p['unapproved_static_contacts'])))
    with (D/'geometry/observability_comparison.csv').open('x',newline='') as f:
        w=csv.DictWriter(f,fieldnames=list(tab[0]));w.writeheader();w.writerows(tab)
    res="""# 观察任务与候选设计

A 的筛查条件为完整投影面积的 20%–24% 位于画内，裁切仅发生在底边。B 沿用原端点，解析入画率为 92.500%。侧面外观盒的八个顶点和贴片的四个顶点在原像素坐标系形成投影凸包。分母为完整凸包面积，分子为与画幅的交面积。该量评估画幅裁切，运行时遮挡、深度、检测和实际交付需要独立观测。

原几何入口为 OBSPOSE-01 的 geometric_pair.py 和 REAPPEAR-01 的 reappear_geometry.Projector。OBSPOSE-02 的 near_geometry.py 记录了相同沉降目标的原投影方法。实际读取并核验 OBSPOSE-03 的原生参考、A/B 六轴、沉降末态与最后两步反馈，SHA-256 见 geometry/pose_geometry_inputs.json 与 geometry/source_endpoint_crosscheck.json。腕部相机 unknown_rgbd 固定于 Link6，以 FK 反算 Link6 至相机 GL 的变换，与封存的手眼矩阵逐项相差小于 10⁻¹⁰。GL 到光学轴翻转为 diag(1,−1,−1)。fx、fy、cx、cy 依次为 395.768291、395.602756、324.996124、250.833984 px。分辨率为 653×489，原深度裁剪界约为 0.01936–96.8055 m。

"""
    p=poses[0];o=p['optics']
    res+=('原 A 的六轴为 %s rad。双指名义参考 −0.025/+0.025 m，沉降实测为 %.9f/%+.9f m。A 相机世界光心 (%s) mm，目标到光心的单位视向 (%s)，工作距离 %.3f mm。完整旋转矩阵位于 candidate_poses/shortlist.json。原自碰最小净距 %.3f mm，原环境最小净距 %.3f mm 为 Link8–工作台，原生端点无非许可接触。该 FCL 值对应沉降实测双指。原出错反馈是去 A 路上的源步 22,963、正式局部步 22,835、仿真钟 45.926 s，停止码 PREGRASP_UNEXPECTED_PHYSICAL_CONTACT。\\n\\n'%( ', '.join('%.7f'%q for q in p['q_rad']),*meta['settled_robot_qpos'][6:8],', '.join('%.3f'%(x*1000) for x in o['camera_world_m']),', '.join('%.5f'%x for x in o['target_to_camera_unit_world']),o['range_m']*1000,cert['original_native_A']['self_min_m']*1000,cert['original_native_A']['world_min_m']*1000)).replace('\\n','\n')
    res+="""
## 候选的观察几何与净距

搜索前登记随机种子、四组关节扰动范围、原 A 严格匹配约束及放宽范围。逐组检查关节限位、光学深度和画幅裁切。严格组检查相机方向、目标系视向、工作及轴向距离、完整投影尺度及水平漂移。扩大范围取工作距离 80–280 mm、相机旋转不超过 25°、目标系视向变化不超过 30°、水平偏移不超过 150 px，完整面积比为原 A 的 0.25–2.50。这些数值是本次设计范围。

共 40,000 组，3,226 组遇光学深度裁剪，32,125 组未满足 A 底裁条件，128 组超出扩大范围。4,521 组进入几何候选，其中 164 组符合严格匹配。108 组的两指分别对 carton 和工作台的净距下界均达到 20 mm。完整输入、筛查状态与指标都已保存。

|终点|入画率 %|工作距离 mm|光心偏移 mm|相机旋转 °|目标视向差 °|完整面积比 A|最大轴改动 rad|最近关节限位 rad|
|---|---:|---:|---:|---:|---:|---:|---:|---:|
"""
    for r in tab:res+='|%s|%.3f|%.3f|%.3f|%.3f|%.3f|%.4f|%.5f|%.5f|\n'%(r['pose_id'],100*r['fov_ratio'],r['range_mm'],r['camera_center_offset_from_A_mm'],r['camera_rotation_from_A_deg'],r['target_view_from_A_deg'],r['complete_area_ratio_A'],r['max_abs_dq_A_rad'],r['closest_arm_joint_limit_rad'])
    res+="""
变化量相对原 A。STRICT_LOCAL 在原 A 严格范围内提高净距。SMALL_CORRECTION 在达到 10 mm 下界的可用候选中具有最小的最大轴改动，放宽了视向和距离。MAX_MARGIN 取得池中最大的四对最小下界，工作距离增至 249.137 mm。其完整投影面积仅余原 A 的 26.787%，保持近似裁切比例必须付出图像面积代价。

|终点|Link7–carton mm|Link8–carton mm|Link7–工作台 mm|Link8–工作台 mm|四对最小 mm|
|---|---:|---:|---:|---:|---:|
"""
    for r in tab:res+='|%s|%.3f|%.3f|%.3f|%.3f|%.3f|\n'%(r['pose_id'],r['L7_box_mm'],r['L8_box_mm'],r['L7_table_mm'],r['L8_table_mm'],r['min_four_pair_mm'])
    res+="""
筛查时将每一指的真实碰撞凸包转换到有限工作台或 carton OBB 局部系，用各坐标方向的正分离间隔获得保守距离下界。上表为入选后按真实三角边界 FCL 距离和分离见证独立复算的净距，两种复算的最大差小于 10⁻¹⁵ m。原 A 的 Link8–carton 同上轮封存的同双指条件结果一致。仅四个 carton–工作台承托点出现在每个提名姿态的名义静态接触表中。三项提名均须接受完整场景 FCL、联合反馈误差及整条路径检查。

复算命令使用 /usr/bin/python3 -B 并设置 PYTHONNOUSERSITE=1、PYTHONDONTWRITEBYTECODE=1、OPENBLAS_NUM_THREADS=1。在与父档同级的独立导出目录放入冻结配置，按脚本 pose_search.py、pose_certify.py、pose_report.py 的顺序执行。全量数值源见 geometry/pose_search_all.npz，二十项独立几何见 geometry/selected_finger_distances.csv，A/B 比较见 geometry/observability_comparison.csv。本项新增物理积分、硬件连接、渲染、控制写入均为 0。
"""
    with (D/'reports/观察任务与候选设计.md').open('x') as f:f.write(res)
if __name__=='__main__':main()