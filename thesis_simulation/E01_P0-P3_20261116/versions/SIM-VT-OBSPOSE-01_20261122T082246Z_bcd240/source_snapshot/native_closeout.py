"""Read back the selected-pair geometry, original settlement and observation gate."""
import json
from pathlib import Path
from native_prepare import ROOT, BASE, read, save, ref, sha


def main():
    old=ROOT/'reports/原生运动学及规划报告.md'
    preliminary=old.read_text()
    local=ROOT/'reports/局部像平面反例_原生几何检查.md'
    # Keep the initial local analysis as a dated intermediate report, with the scope of its zero-step counts explicit.
    local.write_text(preliminary.replace('该对照停在几何匹配阶段。','本局部反例停在几何匹配阶段。').replace(
        '当前独立初始化已经完成零步进几何部分，物理初态未获得稳定支撑资格；本轮正式观察试次、新曝光及动态积分均为 0。',
        '该局部反例计算只涉及零步进几何状态。全项目最终选定另一对构型，其独立沉降计数见主报告。'))
    init=ROOT/'audit/init'
    phys=ROOT/'raw/independent_settled'
    selected=read(ROOT/'plans/geometric_selected_pair.json')
    geom=read(ROOT/'results/geometric_settled_readback.json')
    state=read(phys/'settling_result.json')
    readback=read(init/'independent_camera_settled/readback.json')
    rows=[json.loads(x) for x in (phys/'trajectory.jsonl').read_text().splitlines()]
    assert len(rows)==129 and [x['step'] for x in rows]==list(range(129))
    assert state['passed'] and state['steps']==128 and readback['passed']
    assert selected['match']['geometric_pass'] and not geom['match']['geometric_pass']
    assert [k for k,v in geom['match']['checks'].items() if not v]==['A']
    inputs = [init/'independent_camera_geometry',init/'independent_fixture_rebind',phys,init/'independent_camera_settled']
    stages=[]
    canonical_texture=BASE/'models/frozen_scene/source_rgb_texture.png'
    for stage,root in zip(['reset_FK','fixture_binding','original_worker_settling','new_state_readback'],inputs):
        iso=root/'isolation_result.json'
        assert read(iso)['passed']
        rasters=sorted(p for p in root.rglob('*') if p.is_file() and p.suffix.lower() in ('.png','.jpeg','.jpg','.npy','.npz','.mp4'))
        assert all(p.name=='source_rgb_texture.png' and sha(p)==sha(canonical_texture) for p in rasters)
        stages.append(dict(stage=stage,receipt=ref(iso), physics_steps=128 if root==phys else 0,
            painted_rgb=0,depth_rasters=0,id_or_segmentation_rasters=0,new_rgbd_exposures=0,new_yolo_calls=0,
            asset_copies=[ref(p) for p in rasters]))
    audit=ROOT/'results/native_preparation_receipt.json'
    save(audit,dict(stages=stages,original_asset=ref(canonical_texture),physical_steps=128,
        raw_physical_records=129,initial_and_terminal_step=[0,128],formal_motion_steps=0,formal_attempts=0,
        total_new_rgbd_exposures=0,total_new_rendered_rgb=0,total_new_rendered_depth=0,total_new_rendered_ids=0,
        count_method='Implementation and selected execution branch, per-stage receipts and output inventory; copied input texture byte identity verified.',
        physical_source=ref(phys/'physically_settled_initial_state.json'),support=ref(phys/'settling_result.json'),
        raw_trajectory=ref(phys/'trajectory.jsonl'), subsequent_readback=ref(init/'independent_camera_settled/readback.json'),
        camera_geometry_reader=ref(ROOT/'source/independent_init/prepare_independent.py'),
        projector=ref(BASE/'source_snapshot/native/reappear_geometry.py'),
        worker=ref(ROOT/'source/independent_init_worktree/simulation_validation/a_physics_worker.py'),
        source_branch='a_physics_worker.py lines 492-497 return to fixed-reference preparation; research_carton_settling.py line 269 is sole integration step; independent publish_initial.py only reconstructs physics/FK.',
        closure_commands=0, formal_route_generated=False, settled_world_planning_runs=0,
        settled_geometry=ref(ROOT/'results/geometric_settled_readback.json'), selected_pose_pair=ref(ROOT/'plans/geometric_selected_pair.json'),
        status='BLOCKED_AFTER_SETTLING_A_FOV_ABOVE_FROZEN_UPPER_BOUND'))
    report="""# 原生运动学及规划报告

**停在新沉降状态的几何复核。** 名义目标位姿下，冻结的 A/B 构型通过原生规划和几何匹配。新建物理状态经原 worker 自然沉降后，A 的完整轮廓入画率从 **22.10000% 升至 24.92781%**，超出预登记上限 24% 达 **0.92781 个百分点**。B 的入画率从 95.10147% 升至 97.61049%。其余配对条件通过。正式 A/B 观察试次为 0。[冻结筛查口径](../configs/geometric_match_protocol.json) · [选定配对](../plans/geometric_selected_pair.json) · [沉降后几何原始结果](../results/geometric_settled_readback.json)

## 最终选定构型的名义场景准入

MuJoCo 3.2.3 从全新 MjData、相同 carton 名义位姿、开口 50 mm 和原控制参考开始。原生 MoveIt 1.1.16/FCL 0.6.1 使用原规划器、KDL、测量相机碰撞体和独立双指。新构建只重绑零时刻的真实输入身份。原 ACM 外的唯一场景配对是固定安装 base_link ↔ observed_support。端点全部八轴限位原值通过，MuJoCo 前向结果无机器人接触。[原模型资产及 SHA](../configs/native_source_provenance.json) · [初始几何](../configs/native_static_initial.json) · [原生 ACM、世界物体及端点 FCL](../plans/native_selected_AB/02_positions_result.json) · [对应 MuJoCo 端点](../results/native_static_selected_AB.json)

| 未执行的名义规划段 | 最近外部距离（终点） | IPTP 时长 | 原生稠密后检 | 连续检查的 FCL 样点 | 环境净间隙保守下界 | 自碰净间隙保守下界 |
|---|---:|---:|---:|---:|---:|---:|
| 起点 → A | 20.49261 mm | 44.03119 s | 332 | 1,025 | 18.81704 mm | 109.03145 mm |
| A → B | 27.55244 mm | 0.48737 s | 5 | 257 | 20.42882 mm | 180.40895 mm |

两段原生 RRTConnect 解分别返回两个时标点。连续界针对这些未执行的关节线段和固定的零时刻场景。每个区间按原 URDF 下游支链长度、固定双指伸长、全部碰撞网格顶点半径和精确关节变化，计算任一运动表面到最近样点的最大位移。对环境从 FCL 采样最小距离中扣除此位移，对自碰扣除双倍位移，两者另扣 10⁻⁸ m 数值余量。[起点至 A 回执](../plans/native_selected_AB/03_segment_0_result.json) · [A 至 B 回执](../plans/native_selected_AB/03_segment_1_result.json) · [区间上界与全部样点](../plans/native_selected_linear_bound/continuous_result.json)

## 原生物理初态及停止证据

原 worker 在本轮新固定安装契约内，从 0 s 起检查了名义目标和工作台。零时刻原守卫实际返回 `RESEARCH_CARTON_INITIAL_TARGET_SUPPORT_MISSING`。固定参考预备阶段在原始重力下积分 **128 步 × 2 ms = 0.256 s**。轨迹含第 0 步和第 128 步，共 129 条。实际承托始于第 1 步，稳定窗口为第 28–128 步。末态向上支撑力 0.051499 N、线速度 0.060634 mm/s、最大工作台压入量 0.182114 mm、实际夹指开口 49.99948 mm。独立创建第二份 MjData 对**本轮** 146 个积分量逐位读回，重新求解约束、核查固定安装和原稳定守卫通过。目标中心高度由 6.25000 mm 变为 5.88577 mm，下降 0.36423 mm。[原沉降结果](../raw/independent_settled/settling_result.json) · [129 条物理记录](../raw/independent_settled/trajectory.jsonl) · [新物理状态](../raw/independent_settled/physically_settled_initial_state.json) · [独立重建](../audit/init/independent_camera_settled/readback.json)

四个准备阶段共 **0 次相机渲染、0 张曝光 RGB、0 张曝光深度、0 张 ID 栅格**。初态预检计算投影多边形，固定安装重绑复核碰撞几何，沉降调用原物理分支，独立读回复核物理状态与相机正向运动学。两个 `source_rgb_texture.png` 与原封存纹理逐字节一致。沉降后几何复核以解析投影完成。正式路径、每 2 ms 下发清单、采样图像、YOLO 正式前向、动态运动许可均未产生。[分阶段计数与原分支](../results/native_preparation_receipt.json)

最初贴近 f1391 的局部像平面反例及其原生回执另存，几何搜索使用它解释耦合因素。该反例与最终选定配对分别记账。封存模型、历史物理轨迹和真实设备均未改动。[局部反例](局部像平面反例_原生几何检查.md)
"""
    old.write_text(report)
    print(audit)


if __name__=='__main__':
    main()

