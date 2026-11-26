"""Independent verification of this new source's native and geometric guards."""
import json
from pathlib import Path
import struct
import sys

from audit_contact_native_admission import check, content, sha


ROOT = Path(__file__).resolve().parents[1]
D = ROOT/'plans/approach'
SOURCE = ROOT/'evidence/observed_start.json'
PARENT = ROOT.parent/'SIM-VT-M3-ONLINE-01_20261122T030453Z_7399a9'


def write(path, obj):
    with path.open('x',encoding='utf-8') as output:
        json.dump(obj,output,ensure_ascii=False,allow_nan=False,indent=2)
        output.write('\n')


def packed(values):
    return struct.pack('<'+'d'*len(values),*map(float,values))


def acm(checked):
    names = checked['names']
    matrix = {(a,b): checked['entries'][i][j]=='true' for i,a in enumerate(names) for j,b in enumerate(names)}
    defaults = dict(zip(checked['default_names'],checked['default_values']))
    return matrix, defaults


def actual_acm_changed(before, after):
    x, de0 = acm(before)
    y, de1 = acm(after)
    assert de0 == de1
    # New scene object rows default to disallowed. Added false entries preserve that default.
    return sorted({tuple(sorted(pair)) for pair in set(x)|set(y) if x.get(pair,False)!=y.get(pair,False)})


def main():
    source = content(SOURCE)
    native = content(D/'native_admission.json')
    trajectory = content(D/'reference_trajectory.json')
    closure = content(D/'closure_admission.json')
    scene = content(D/'actual_source_result.json')
    scene_guard = content(D/'independent_static_closure_witness.json')
    preparation = content(ROOT/'audit/independent_native_launch.json')
    design = content(ROOT/'configs/approach/independent_candidate_protocol.json')
    old = content(PARENT/'plans/approach/closure_admission.json')
    isolation = content(D/'isolation_result.json')
    report = check(ROOT)
    state_sha = sha(SOURCE)
    state_xyz = source['qpos'][8:11]
    assert state_sha != sha(PARENT/'evidence/observed_start.json') and source['is_independent_source_group']
    assert state_sha == native['source_sha256'] == closure['source_sha256'] == scene['source_sha256']
    assert source['source_step'] == native['source_step'] == closure['source_step'] == trajectory['source_step']
    assert source['simulation_time_s'] == native['source_time_s'] == closure['source_time_s'] == trajectory['source_time_s']
    assert source['source_group_id'] == native['source_group_id'] == closure['source_group_id'] == trajectory['source_group_id']
    assert source['run_id'] == native['source_run_id'] == trajectory['continuation_of']
    robot = [scene['actual_start_readback'][k] for k in source['robot_named_qpos']]
    assert packed(robot) == packed(list(source['robot_named_qpos'].values()))
    assert packed(list(scene['actual_start_readback'].values())[-2:])==packed(source['qpos'][6:8])
    assert trajectory['fixed_finger_ctrl_m'] == source['ctrl'][6:8] == [-.025,.025]
    assert native['reference_sha256']==closure['reference_sha256']!=sha(PARENT/'plans/approach/reference_trajectory.json')
    assert trajectory['samples'][0]['arm_position_rad']==source['ctrl'][:6]
    assert trajectory['samples'][-1]['arm_position_rad']==closure['approach_arm_final_rad']==old['approach_arm_final_rad']
    assert native['original_native_dense_rad']==.005 and native['exact_reference_grid_s']==.002
    changed = actual_acm_changed(scene['collision_acm_before'],scene['collision_acm_after'])
    assert changed == [('base_link','observed_support')]
    observed = {r['id']:r for r in source['world_objects']}
    compiled = {r['id']:r for r in scene['world_objects']}
    assert set(observed)==set(compiled)=={'observed_support','carton_work_support','diagnostic_target'}
    for name,row in compiled.items():
        assert row['type']==observed[name]['type']=='box'
        assert packed(row['size'])==packed(observed[name]['size'])
        assert packed(row['transform'])==packed(observed[name]['transform'])
    params=('initial_commanded_opening_m','minimum_commanded_opening_m','closure_opening_speed_m_s',
            'actuator_speed_limit_per_side_m_s','closing_steps','closing_decrement_intervals','arrival','phase')
    assert all(closure[k]==old[k] for k in params)
    assert closure['offline_static_evidence']['sha256']==sha(D/'independent_static_closure_witness.json')
    witnesses = [scene_guard['nominal_static'],scene_guard['measured_prior_arm_only_static']]
    assert all(x['status']=='PASS' and x['synthetic_static_witness_not_dynamic_contact'] and x['new_mj_steps']==0 and
        all(r['finger_side']=='right' and r['pad_region_qualified'] and r['active_force_contact']
            for r in x['active_finite_pad_contacts']) for x in witnesses)
    assert sha(ROOT/preparation['native_helper']['path'])==preparation['native_helper']['sha256']==native['native_binary_sha256']
    assert sha(ROOT/design['camera_condition']['path'])==design['camera_condition']['sha256']==native['camera_condition_sha256']
    assert sha(ROOT/'audit/independent_native_manifest.json')==isolation['source_manifest_sha256']
    assert isolation['sandbox']['private_namespace_verified'] and not isolation['seccomp']['network_syscalls_permitted']
    report.update(independent_snapshot_sha256=state_sha,new_source_step=source['source_step'],
        source_time_s=source['simulation_time_s'],new_carton_xyz_m=state_xyz,actual_fingers_m=source['qpos'][6:8],
        original_mount_acm_changed_allowed_pairs=[list(pair) for pair in changed],native_wall_s=isolation['wall_sec'],
        camera_condition=design['camera_condition'],old_grasp_target_unchanged=True,old_trajectory_not_reused=True,
        nominal_right_witness_opening_m=witnesses[0]['witness_opening_coordinate_m'],
        archive_arm_right_witness_opening_m=witnesses[1]['witness_opening_coordinate_m'],
        geometric_witnesses_new_physics_steps=0,start_and_transit_discrete_only=True,formal_trial_launched=False)
    write(ROOT/'audit/independent_native_readback.json',report)
    # The live source-specific pad regression exactly inherits the frozen shape, limits and checked nominal witness.
    source_region_file=ROOT/'configs/contact_regions.json'
    source_region=content(source_region_file)
    old_region=content(PARENT/'configs/contact_regions.json')
    keys=('source_snapshot_sha256','source_step','source_time_s')
    assert all(source_region[k]==old_region[k] for k in old_region if k not in keys)
    assert tuple(source_region[k] for k in keys)==(state_sha,source['source_step'],source['simulation_time_s'])
    write(ROOT/'audit/contact_region_regression.json',dict(status='CONTACT_REGION_REGRESSION_PASS',
          source_snapshot_sha256=state_sha,config_sha256=sha(source_region_file),
          new_mj_steps=0, control_writes=0, official_vision_exposures=0,
          static_preview_cases=[x['role'] for x in witnesses], frozen_pad_polygons_and_guards_unchanged=True,
          fresh_geometry_witness_sha256=closure['offline_static_evidence']['sha256'],
          live_actual_arrival_witness_still_required=True,mechanical_net_gap_claim=False))
    msg = f'''# P4 原生规划与碰撞守卫

新初始化源步 {source['source_step']}，仿真时间 {source['simulation_time_s']:.6f} s，状态 SHA-256 为 `{state_sha}`。MoveIt 读回八个关节，左右指位置分别为 {source['qpos'][6]:.12f} m 和 {source['qpos'][7]:.12f} m。碰撞对象直接使用本轮物理沉降后模型读出的 carton 及两块固定支撑，ACM 仅保留原基座安装允许对 `base_link / observed_support`。

使用原生 RRTConnect、FCL 和 IPTP 单独求解 C01 的无接触接近与末段到位。夹持位姿保留原 C01。按 0.005 rad 原生稠密复核及 2 ms 精确执行参考网格核对限位和碰撞。共 {report['distinct_reference_boundaries']} 个独立离散边界，世界最小距离 {report['min_world_distance_m']*1000:.3f} mm，自碰最小距离 {report['min_self_distance_m']*1000:.3f} mm。结论限于已检查的离散网格。

原有限夹指工作区、闭合速度、开口下限及到位保护保持冻结。对本轮 carton 的无步进 MuJoCo 私有几何扫查在夹持参考位确认右指工作面可达。原到位实时保护仍需检查真实执行状态。原生规划隔离累计 {report['native_wall_s']:.2f} s，实际积分、视觉推理和硬件连接均为 0。

记录位于 `plans/approach/`，逐边界复核和接触区域回执位于 `audit/`。本阶段检查 `PASS`，只证明新状态下的原生计划与预备几何证据成立。
'''
    with (ROOT/'reports/P4_独立初始化原生规划.md').open('x',encoding='utf-8') as output:
        output.write(msg)
    print(json.dumps(report,ensure_ascii=False,indent=2))


if __name__=='__main__':
    main()
