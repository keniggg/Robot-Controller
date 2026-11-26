"""Write a self-contained, hashed offline causal comparison; no ROS imports."""
import hashlib,json
from pathlib import Path
W=Path('/home/zhuyupei/alicia_wa_full/.worktrees/protocol-v3-upgrade')
M=Path('/home/zhuyupei/ssd_data/实验记录/Robot-Controller/maintenance/r27_observation_planning_20261102')
E=M/'evidence_compare'
def sha(p):return hashlib.sha256(Path(p).read_bytes()).hexdigest()
def read(p):return json.loads(Path(p).read_text())
names=['fk_request310_original_gaps_2sec','fk_request310_raw_gaps_2sec','fk_request310_registered_r2_2sec','fk_request310_enclosed_original_gaps_2sec','fk_request310_enclosed_registered_2sec','fk_current_proposal_zero_2sec','fk_current_proposal_zero_full']
rows=[]
for name in names:
    p=E/name/'result.json';r=read(p);endpoints=[]
    for c in r['candidates']:
        e=c['endpoint_checks'];checks={k:v['ok'] for k,v in e.items() if isinstance(v,dict) and 'ok' in v}
        assert all(checks.values()) and e['within_original_joint_limits']
        endpoints.append(dict(direction_gap_index=c['direction_gap_index'],binding=c['binding'],checks=checks,
            angle_deg=e['missing_side_view_gain']['angle_deg'],gain_m=e['missing_side_view_gain']['predicted_new_side_gain_m'],gain_threshold_m=e['missing_side_view_gain']['effective_gain_target_m'],
            conditional_support_lower_m=e['conditional_endpoint_support']['minimum_support_clearance_lower_bound_m'],support_threshold_m=e['conditional_endpoint_support']['required_support_clearance_m'],
            arrival_halfspace_minimum_m=min(e['arrival_error_box_visibility']['halfspace_clearance_lower_bounds_m']),nominal_image_edge_px=e['working_volume']['minimum_image_edge_distance_px'],required_image_margin_px=e['working_volume']['required_image_margin_px'],
            measured_support_pixels=e['measured_support_projection']['support_pixels'],qualifying_support_quadrants=e['measured_support_projection']['qualifying_quadrants'],
            tool_translation_delta_m=e['tool_translation_delta_m'],within_original_joint_limits=True,
            complete_path_checked=c['complete_path_checked'],whole_arm_collision_checked=c['whole_arm_collision_checked'],actual_arrival_measurement_required=c['actual_arrival_measurement_required']))
    rows.append(dict(name=name,path=str(p),sha256=sha(p),count=len(endpoints),wall_sec=r['actual_wall_sec'],cpu_sec=r['cpu_sec'],original_2second_wall_budget=r['original_2second_wall_budget'],
        first_pass_iterations=r['first_pass_iterations'],clock_scale=r['clock_scale'],proposal_image_reserve_px=r.get('proposal_image_reserve_px',4),status=r['audit']['status'],endpoints=endpoints,
        accepted_directions=[d for d in r['audit']['directions'] if d['accepted']]))
pos=E/'request310_enclosed_registered_source_r1';neg=E/'request310_enclosed_original_gaps_source_r1'
p,n=read(pos/'source.json'),read(neg/'source.json')
assert p['source']==n['source'] and p['arrival_audit']==n['arrival_audit']
assert p['current_joint_positions']==n['current_joint_positions'] and p['joint_error_bounds_rad']==n['joint_error_bounds_rad'] and p['endpoint_error_bounds_rad']==n['endpoint_error_bounds_rad']
assert sha(pos/'source.npz')==sha(neg/'source.npz') and p['gaps']!=n['gaps']
replay=read(E/'same_station_registered_enclosure_r1/request_310.json')
material_path=M/'planner_analysis/same_station_materialization_r1/result.json';material=read(material_path)
material_rows=[]
for r in material['rows']:
    d=r['diagnostics'];material_rows.append(dict(name=r['name'],proposal_count=d['proposal_count'],materialized_count=d['materialized_count'],plan_phase=d['plan_phase'],contact_execution_gate_deferred=d['contact_execution_gate_deferred'],timing=r['timing'],object_points_sha256=r['object_points_sha256'],surface_points_sha256=r['surface_points_sha256'],recorded_exact_comparison=r.get('recorded_exact_comparison')))
assert material['rows'][-1]['object_points_sha256']==replay['enclosed_geometry']['object_points_sha256']
mgaps=material['rows'][-1]['gaps'];egaps=p['gaps'];differences=[]
for i,(a,b) in enumerate(zip(mgaps,egaps)):
    diff={k:[a.get(k),b.get(k)] for k in set(a)|set(b) if a.get(k)!=b.get(k)}
    assert set(diff)<=set(['initial_camera_origin_base_m'])
    differences.append(dict(index=i,differences=diff))
fixtures={}
for folder in [pos,neg,E/'same_station_registered_enclosure_r1']:
    for f in sorted(folder.iterdir()):
        if f.is_file():fixtures[str(f)]=dict(bytes=f.stat().st_size,sha256=sha(f))
helper_hashes={str(f.relative_to(W)):sha(f) for f in (W/'.runtime/r27_observation_planning_20261102/evidence_replay').glob('*.py')}
report=dict(schema=1,scope='sealed_offline_causal_comparison_no_execution_authority',source_stamp_ns=p['source']['binding']['snapshot_stamp_ns'],source_frames_ns=replay['source_stamps_ns'],retained_surface_stamps_ns=p['gaps'][0]['source_view_stamps_ns'],
    causal_control=dict(same_source_npz_sha256=sha(pos/'source.npz'),same_current_geometry=True,same_TF_and_raw_RGBD=True,same_arrival_projection=True,same_measured_joints_and_original_error_bounds=True,only_planner_input_difference='gaps: retained initial measurement versus newly registered and conservatively enclosed current measurement'),
    initial_and_request2_reconstruction=dict(path=str(E/'same_station_registered_r3/result.json'),sha256=sha(E/'same_station_registered_r3/result.json'),point_sha_center_size_exact_for_both=True),
    raw_current_geometry_matches_recorded_message=replay['captured_geometry_comparison'],registration=replay['registration'],enclosure=replay['enclosure_audit'],snapshot_quality=replay['snapshot_quality'],runs=rows,
    materialization=dict(path=str(material_path),sha256=sha(material_path),independent_agent='observation_planner_rootcause',rows=material_rows,gap_comparison=differences,only_gap_difference='initial camera origin floating-point ULP approximately 3e-17 m; our fixture preserves the original retained gap origin exactly'),
    fixtures=fixtures,helper_hashes_at_report_time=helper_hashes,
    physical_verification=dict(ROS_initialized=False,ROS_or_device_calls=False,motion_requested=False,source_freshness_restored=False,complete_path_checked=False,physical_grasp_verified=False),
    diagnosis='Observation prefix updated raw current geometry/TF while retaining initial surface/gaps. Actual later input has registerable measured evidence; original conservative enclosure and original contact materialization still leave visual deficit, while coherent refreshed gaps admit original-gate observation endpoints.',
    proposed_generic_repair='Bind an explicit same-station refresh transaction to the current session/identity/source, use original registration and conservative enclosure, recompute actual original contact diagnostics and measured gaps, cancel the old request and require a later fresh request before planning. Preserve original pose/path/admission gates; do not seed with historical q.',
    limitations=['No mathematical global infeasibility conclusion from failed searches.', 'The original FK budget is cooperative. Positive enclosed run total wall is 2.030061s; accepted endpoint direction cost is 0.114752s and all accepted endpoints passed the original deadline check. Late tail calls add no accepted endpoint.', 'The initial source freeze has 13 exact original audit fields. Later request310 has no full source audit; actual raw/TF are independently reread and raw geometry matches recorded ObjectGeometry, then original offline registration/enclosure creates a conservative counterfactual.', 'Geometry proposal count 17 does not mean 17 executable contact candidates. Initial materialization is16; refreshed enclosed materialization is0. Downstream path planning remains untested here.', 'All source clocks, stamps and identities are historical. Offline reconstruction grants no new source lifetime or motion authority.'],
    excluded_analysis_scratch=dict(same_station_registered_r1='helper exception before output, nonexistent GeometryEstimate.support_points_base; no physical result',same_station_registered_r2='helper exception while formatting Vector3; only request1 NPZ exists, no complete comparison',request310_registered_source_r1='contained 7 accepted joints including gripper; replaced by name-mapped six arm joints r2',fk_request310_registered_2sec='invalid input shape7, not evidence of physical infeasibility',fk_request310_registered_full='invalid input shape7, not evidence of physical infeasibility'))
O=E/'same_station_causal_comparison_r1';O.mkdir(exist_ok=False)
(O/'result.json').write_text(json.dumps(report,ensure_ascii=False,indent=2)+'\n')
lines=['同站位证据刷新：封存输入因果对照','',
'在同一份 request310 保守融合源（NPZ SHA '+sha(pos/'source.npz')+'）上，仅改变缺侧统计：旧统计得到0个端点；真实配准、保守包络后重测的统计得到2个端点。均保留原2秒协作预算、96次迭代、4px提议余量和全部最终端点门。',
'', '这是离线候选端点证据；没有恢复历史时效，没有ROS/设备调用，没有检查整条路径，也没有证明实物抓取成功。','',
'| 输入 | 合格端点 | 实际 wall / CPU 秒 |','|---|---:|---:|']
for r in rows:lines.append('| '+r['name']+' | '+str(r['count'])+' | %.6f / %.6f |'%(r['wall_sec'],r['cpu_sec']))
lines+=['','正例整体wall为2.030061秒，不能写成整轮两秒内完成。首个合格方向本身耗时0.114752秒，收录时仍通过原deadline检查；尾部原生调用超时未收录新端点。','',
'两端点：预测新侧增益3.196508/3.398992 mm（要求3 mm）；条件支撑下界3.247048/3.100000 mm（要求3 mm）；arrival error box最小半空间下界1.781323/1.137740 mm（要求≥0）；均通过真实测量支撑4象限、原24px图像边界和原关节限位/余量。','',
'真实后续源：request310，stamp1793674756935476779，5帧来源保持原日志stamp。配准1222个inliers、94.73%overlap、RMSE0.225288 mm。原保守包络将raw OBB 77.108×27.571×21.246 mm 扩大至80.320×29.633×22.214 mm，未缩小几何。','',
'独立完整接触materialization：初始17个几何提议→16；后续raw geometry+registered surface为17→14；正确enclosed geometry+registered surface为17→0。不能用几何提议数量声称接触合格。完整接触diagnostics产生的7个gap与本FK输入除初始相机原点约3e-17m ULP外逐值一致。','',
'根因证据支持：observation_prefix更新当前raw几何/TF，但其near_field inactive路径不把可配准新测量纳入saved surface，缺侧统计继续保留初始stamp。修复应同步登记表面、保守包络和真实接触diagnostics，更新绑定后取消旧请求，由后续新帧重新规划；不延长旧源时效，不写死候选或历史q，不改变最终门。','',
'精确路径、SHA256、每项门余量、所有对照和分析失败草稿说明见同目录 result.json。旧的“两轮观察证据与FK诊断.md”仍是前阶段冻结源分析，本报告补充其未完成的同站位刷新因果证据。']
(O/'同站位证据刷新因果对照.md').write_text('\n'.join(lines)+'\n')
assert read(O/'result.json')==report
print(json.dumps(dict(output=str(O),result_sha256=sha(O/'result.json'),report_sha256=sha(O/'同站位证据刷新因果对照.md')),ensure_ascii=False))
