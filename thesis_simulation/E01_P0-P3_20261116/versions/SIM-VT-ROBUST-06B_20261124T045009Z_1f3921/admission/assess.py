"""Recompute the offline admission decision; it has no actuator or integrator interface."""
import csv, math, sys
from pathlib import Path
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'audit'))
from sources import ROOT,sha,j,save,write_rows,verified

def evaluate():
    bind=j(ROOT/'local_geometry_binding/binding.json')
    p0=j(ROOT/'initial_state_identity/readback/receipt.json')
    a=j(ROOT/'discrete_energy_defect/route_A_certificate.json')
    e=j(ROOT/'discrete_energy_defect/first_native_energy.json')
    final_energy=j(ROOT/'discrete_energy_defect/route_A_final.json')
    assert final_energy['permitted_steps']==0 and final_energy['cumulative_positive_defect_until_verified_hold_end_upper_J'] is None
    assert all(sha(ROOT/name)==h for name,h in final_energy['evidence_sha256'].items())
    b=j(ROOT/'interval_transition/interval_coverage.json')
    trial=j(ROOT/'tests/result.json')
    time=j(ROOT/'settling_bounds/settling_times.json')
    src=j(ROOT/'native_discrete_model/map.json')
    first=j(ROOT/'interval_transition/first_boundary.json');x=p0['bench_restored_state_hash']
    assert x==a.get('source_state_sha256',first['initial'])==first['initial']==e['source_state_sha256']==b['initial_hash']
    assert p0['frozen_path_hash']==e['path_sha256']==b['path_hash']==bind['trajectory_sha256']
    assert first['native_steps_executed']==e['executed_mj_steps']==trial['new_integrations']==0
    assert src['integrator']=='implicitfast' and src['timestep_s']==.002
    assert bind['nonresolved']==0 and bind['lower_m']>0 and bind['all_85_original_pairs']
    assert p0['local_108_matched']==108 and p0['historical_146_matched']==146 and p0['source_after_scratch_exact']
    assert a['status']=='BLOCKED' and b['route_B_full_stop']=='BLOCKED'
    assert b['native_covered_edges']==first['certified_native_edges_from_exact_start']==1 and b['full_native_stop_covered_prefix_count']==0
    assert e['positive_defect_strict_upper_J']==0 and a['cumulative_until_actual_settle_and_finite_hold_J'] is None
    assert trial['new_asserted_cases']==trial['passed'] and time['all_settled_upper_sim_s'] is None
    previous=j(verified('a','admission/first_integration.json'))
    rows=[]
    for item in previous['matrix']:
        k=item['id']
        updated={
        'A':('PASS','43.497049 mm，原85对，连续闭域身份已复核','local_geometry_binding/binding.json'),
        'B':('PASS','名义往返 247 行和连续参考保持冻结','local_geometry_binding/binding.json'),
        'C':('BLOCKED','共同首边可证；原生非单点后继、停稳与保持覆盖不足','stop_reachable_sets/combined_certificate.json'),
        'D':('PARTIAL','冻结参考速率与首个离散边界可核验，八轴全程实际界仍缺','settling_bounds/conditional_kinematics.csv'),
        'H':('PASS','继承源步与单调墙钟关联及实际静态取样；端到端最坏期限另由 O 审核','initial_state_identity/readback/derived_on_scratch.json'),
        'I':('PASS','恢复的参考姿态零步实际复核 85 对','initial_state_identity/readback/static_fcl.json'),
        'K':('PASS','恢复在私有网络、PID、挂载与 seccomp 隔离环境完成','initial_state_identity/readback/receipt.json'),
        'L':('PASS','108项本模型实际初态与模型、路径、场景身份绑定；146项分模型复核','initial_state_identity/readback/receipt.json'),
        'N':('BLOCKED','缺少覆盖运行、制动及保持的有限正预算','admission/首次积分预算.json'),
        'O':('PARTIAL','已验证软件看门狗；端到端动态接收、异常退出最坏时间与期限均未绑定','settling_bounds/wall_clock_counterexamples.csv')}
        status,why,evidence=updated.get(k,(item['status'],item['reason'],'../'+verified('a','admission/first_integration.json').parents[1].name+'/admission/first_integration.json'))
        rows.append(dict(id=k,gate=item['gate'],status=status,reason=why,evidence=evidence))
    assert len(rows)==15
    cert=dict(scope='frozen 06A stop_bench and 247-row path; offline, private MuJoCo 3.2.3',model_sha256=bind['model_sha256'],scene_sha256=bind['scene_sha256'],
      path_sha256=bind['trajectory_sha256'],state_sha256=x,route_A='BLOCKED',route_B='BLOCKED',
      native_common_edges=1,first_unresolved_native_transition=[1,2],positive_energy_defect_first_edge_upper_J=0.,
      positive_energy_defect_all_stop_and_hold_upper_J=None,reference_prefixes=247,finite_timing_combinations=493,
      complete_prefixes=0,first_exit_in_actual_trajectory=None,all_settled_time_s=None,actual_stop_clearance_lower_m=None,
      bound_at_enclosed_configurations_m=bind['lower_m'],unconditional_reachable_set_subset='UNPROVEN',
      first_integration='BLOCKED',motion_authorized=False,
      phases=[dict(phase=phase,covered='shared first edge where applicable',full_native_coverage=False)
       for phase in ('normal run','request published, awaiting acceptance','accepted, awaiting freeze','arm settling','fingers settling','all settled','finite hold end')],
      proof_files={p:sha(ROOT/p) for p in ('initial_state_identity/readback/receipt.json','local_geometry_binding/binding.json','discrete_energy_defect/route_A_certificate.json',
              'discrete_energy_defect/route_A_final.json','discrete_energy_defect/first_native_energy.json','interval_transition/first_boundary.json','interval_transition/interval_coverage.json','settling_bounds/settling_times.json')})
    budget=dict(permitted_native_steps=0,permitted_simulation_seconds=0.0,approved_dynamic_wall_timeout_s=None,approved_dynamic_hold_duration_s=None,
                approved_dynamic_storage_bytes=None,watchdog_qualified_termination_deadline_s=None,planned_run_intervals=246,approved_execution_intervals=0,
                qualified_arm_deceleration_steps=None,qualified_finger_deceleration_steps=None,qualified_hold_intervals=None,
                physical_criteria=None,physical_trial_id=None,retries=0,require_separate_future_execution_authorization=True,
                reason='原生全时域停止证书未闭合，未签发任何正预算，未调用积分权限。')
    decision=dict(task='SIM-VT-ROBUST-06B',result='FIRST_INTEGRATION_BLOCKED',reviewed_gates=15,
                  gate_counts={s:sum(r['status']==s for r in rows) for s in ('PASS','PARTIAL','BLOCKED')},
                  stages=dict(P0='PASS',P1='PASS_SOURCE_MAPPING',P2='PARTIAL',P3='PARTIAL_FULL_STOP_BLOCKED',P4='PARTIAL',P5='PASS',P6='PASS',
                              P7='BLOCKED',P8='COMPLETED'),zero_integrations=True,actual_counts=dict(native_integrations=0,physical_trials=0,actuator_dispatches=0,
                     physical_groups_added=0,hardware_connections=0,ROS_motion=0,RGBD_exposures=0,YOLO_forwards=0,rendering=0,formal_method_B_motion=0),
                  isolated_complete_state_restorations=2,restored_private_CTRL_slots=16,transfer_to_physical_controller=0,M0_M6='HOLD')
    return rows,cert,budget,decision
if __name__=='__main__':
 rows,cert,budget,decision=evaluate()
 if '--archive' in sys.argv:
    save('stop_reachable_sets/combined_certificate.json',cert);save('admission/首次积分预算.json',budget)
    write_rows('admission/准入矩阵.csv',rows);save('admission/decision.json',decision)
 print(decision['result'],decision['gate_counts'])
