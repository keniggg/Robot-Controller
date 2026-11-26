"""Read verified 06C results into the offline supervisor and 14 admission requirements."""
from pathlib import Path
import hashlib,json,sys
ROOT=Path(__file__).resolve().parents[1]
sys.path[:0]=[str(ROOT/"audit"),str(ROOT/"supervisor_tests")]
from io06c import get,sha,dump,csv_write,records,verified
from certificate_review import phase_review
def read(name): return get(ROOT/name)

def evaluate():
    identity=read("geometry_binding/binding.json");fp=read("interval_transition/finite_coverage.json")
    curve=read("interval_transition/inflight.json");en=read("soft_constraint_energy/final_energy_certificate.json")
    equilibr=read("equilibrium/root_certificate.json");policy=read("prefix_coverage/policy_counterexample.json")
    terminals=read("terminal_invariant/ellipsoid_certificate.json");w=read("terminal_invariant/ellipsoid_witness_result.json")
    budget=read("soft_constraint_energy/energy_budget.json");g=read("geometry_binding/local_safe_domain.json")
    entry=read("terminal_invariant/finite_entry_certificate.json")
    assert entry["concrete_source_sha256"]==fp["state_hash"] and entry["inflight_source_sha256"]==curve["extra_npz_sha256"]
    assert entry["inside_at_last_boundary"]==247 and entry["latest_final_suffix_entry_relative_steps"]==142
    tests=read("supervisor_tests/receipt.json")
    ids={k:identity[k+"_hash"] for k in ("model","scene","local_domain","equilibrium","path","controller")}
    ids["initial_state"]=identity["source_state_hash"]
    actual={"model":sha(verified("PREP","models/stop_bench/model.xml")),
            "scene":sha(verified("PREP","models/stop_bench/scene_contract.json")),
            "local_domain":sha(ROOT/"geometry_binding/local_safe_domain.json"),"equilibrium":sha(ROOT/"equilibrium/bound_candidate.json"),
            "path":sha(ROOT/"equilibrium_search/bench_path.npz"),"initial_state":fp["new_source_state_sha256"]}
    files={k:sha(verified("PREP","source/"+k)) for k in ("stop_owner.py","stop_owner_adapter.py")}
    files.update({k:sha(verified("06A","controller_integration/"+k)) for k in ("boundary.py","native_port.py")})
    actual["controller"]=hashlib.sha256(json.dumps(files,sort_keys=True,separators=(",",":")).encode()).hexdigest()
    assert ids==actual and equilibr["certified_roots"]["B_adjusted_reference"]["real_balance_root_in_domain"]
    assert en["state_graph_sha256"]==fp["state_hash"] and en["inflight_extension_sha256"]==curve["extra_npz_sha256"]
    assert identity["continuous_lower_m"]>0 and identity["interval_pairs"]==85 and identity["unresolved"]==0
    assert fp["normal_edges"]==246 and fp["logical_stop_cases"]==policy["passed_software_expected_refusals"]==493
    assert curve["total_finite_edges"]==en["total_proved_finite_edges"] and en["remaining_after_finite_bounds_J"]>0
    assert en["whole_stop_and_physical_hold_sum_upper_J"] is None and policy["real_policy"] is None
    assert terminals["full_native_invariance"]=="UNPROVEN" and w["points_with_remainder_above_sufficient_threshold"]>0
    force=records(ROOT/"equilibrium/static_force_interval.csv")
    residual=[max(abs(float(x["force_lower"])),abs(float(x["force_upper"]))) for x in force if x["configuration"]=="B_adjusted_reference"]
    # Upper norm from the exact-real force-balance certificate bounds every component.
    # The request to the reviewer is for the full validated stop-to-HOLD horizon.
    evidence=dict(identities=actual,equilibrium_residual=residual,
        residual_budget=[equilibr["certified_roots"]["B_adjusted_reference"]["static_balance_residual_norm_upper"]]*8,
        consecutive_native_edges=fp["normal_edges"],storage_upper_J=budget["domain_position_storage_strict_upper_J"],
        certified_storage_cap_J=budget["domain_position_storage_strict_upper_J"],
        cumulative_positive_defect_J=en["whole_stop_and_physical_hold_sum_upper_J"],available_budget_J=en["conditional_energy_budget_J"],
        geometry_q=list(zip(g["lower"],g["upper"])),terminal_image_inclusion_proved=False,
        settling_upper_sim_s=en["qualified_finite_settling_upper_s"],hold_end_upper_sim_s=None,
        eight_axis_physical_policy_bound=False,completed_branches=[],termination_bound_verified=False)
    stop=phase_review(evidence,ids)
    assert stop["result"]=="BLOCKED" and "second_native_edge" not in stop["findings"]
    assert "physical_policy" in stop["findings"] and "terminal_invariance" in stop["findings"]
    rows=[]
    def gate(letter,item,status,outcome,name):
        assert (ROOT/name).is_file()
        rows.append(dict(id=letter,requirement=item,status=status,evidence=outcome,file=name,sha256=sha(ROOT/name)))
    gate("A","初始状态身份","PASS","本次设计的108槽完整向量按字节安装和回读，另留旧起点身份。","equilibrium/bound_candidate.json")
    gate("B","安全静态平衡","PASS","实数静力根包含于域内，原生有限精度残差已核验。","equilibrium/root_certificate.json")
    gate("C","局部连续几何","PASS","85对重算，未决0。","geometry_binding/geometry_proof.json")
    gate("D","原生2至4ms","PASS","机器、初态和参考绑定；对旧初态及新设计分别闭合。","interval_transition/new_edges.json")
    gate("E","后续全部离散传播","PARTIAL","运行246边及各最后参考位置后247边已核验，实际保持末端缺失。","interval_transition/inflight.json")
    gate("F","累计正能量缺陷","PARTIAL","有限图全边均有向上界，实际停稳及合格保持时域未定。","soft_constraint_energy/final_energy_certificate.json")
    gate("G","停止可达集的几何包含","PARTIAL","61,255条有限数学边留在局部位置域；到合格保持末端的全时域包含待证。","interval_transition/verification.json")
    gate("H","有限停稳时间","BLOCKED","247/247 最迟在第142个边界进入数学候选集；八路物理速度、驻留及保持时长无绑定。","prefix_coverage/policy_counterexample.json")
    gate("I","终端保持不变集","BLOCKED","矩形有越界反例；椭球的统一余项充分条件被反例排除。","terminal_invariant/ellipsoid_witness_result.json")
    gate("J","247个停止前缀完整覆盖","BLOCKED","247/247 进入候选椭球；八轴停稳至合格保持结束的完整覆盖为0/247。","prefix_coverage/247_prefixes.csv")
    gate("K","493个时序分支","PARTIAL","全部已枚举并核对软件拒绝和有限几何窗；合格终端覆盖为0/493。","prefix_coverage/493_branches.csv")
    gate("L","八路STOP/HOLD","PASS",str(tests["passed"] if "passed" in tests else tests["new_passes"])+"个新软件断言通过，冻结、围栏和故障行为另按493个分支核验。","supervisor_tests/receipt.json")
    gate("M","原模型和控制所有者身份","PASS","模型、场景、控制器四个源文件及85对名单逐字节核对。","geometry_binding/binding.json")
    gate("N","墙钟超时和异常退出","PARTIAL","已有软件看门狗；调度和异常终止无可承诺的最坏墙钟期限。","prefix_coverage/policy_counterexample.json")
    return ids,stop,rows

if __name__=="__main__":
    ids,check,rows=evaluate()
    counts={s:sum(r["status"]==s for r in rows) for s in ("PASS","PARTIAL","BLOCKED")}
    if "--archive" in sys.argv:
        csv_write("admission/准入矩阵.csv",rows);dump("supervisor_tests/真实证据审查.json",dict(scope="real archived version on the full physical stopping horizon",**check))
        fields=dict(permitted_native_steps=0,permitted_simulation_seconds=0.,approved_execution_steps=0,
            approved_deceleration_steps=None,arm_settled_upper_sim_s=None,finger_settled_upper_sim_s=None,
            all_settled_upper_sim_s=None,qualified_hold_steps=None,approved_wall_deadline_s=None,approved_exit_deadline_s=None,
            approved_dynamic_storage_bytes=None,retries=0,trial_id=None)
        dump("admission/首次积分预算.json",fields)
        decision=dict(task="SIM-VT-ROBUST-06C",result="FIRST_INTEGRATION_BLOCKED",matrix_counts=counts,
            source_binding=ids,reference_scope="06C only: time and J1 preserved from 06A; other seven channel references changed",
            finite_case_count=493,completed_hold_prefixes=0,completed_hold_branches=0,
            physical_criterion=None,formal_method_B="not executed",M0_M6="HOLD",
            actual_counts={k:0 for k in ("native_integrations","physical_trials","external_actuator_dispatches",
                    "hardware_connections","ROS_motion","RGBD_exposures","YOLO_forwards","scene_rendering","method_B_motion","training")})
        dump("admission/decision.json",decision)
        result=dict(binding=ids,finite_mathematical_intervals=61255,finite_inclusion=True,
             first_unproved_time="after the proved finite window on each branch; longer prefix-0 diagnostic separately documented",
             finite_entry=read("terminal_invariant/finite_entry_certificate.json"),represented_reference_prefixes=247,represented_reference_orderings=493,passing_full_stop_prefixes=0,
             full_horizon_cumulative_defect_J=None,qualified_finite_hold_end_time_s=None,
             new_measurements_of_dynamic_response=0,first_integration=decision["result"],
             named_certificates={f:sha(ROOT/f) for f in ["geometry_binding/binding.json","equilibrium/root_certificate.json",
              "interval_transition/finite_coverage.json","interval_transition/verification.json","interval_transition/inflight.json",
              "soft_constraint_energy/final_energy_certificate.json","terminal_invariant/rectangle_counterexample.json",
              "terminal_invariant/ellipsoid_certificate.json","terminal_invariant/ellipsoid_witness_result.json","terminal_invariant/finite_entry_certificate.json",
              "terminal_invariant/quantized_certificate.json","stop_reachable_sets/prefix0_orbit.json","prefix_coverage/policy_counterexample.json",
              "admission/准入矩阵.csv","admission/首次积分预算.json","admission/decision.json"]})
        dump("stop_reachable_sets/combined_certificate.json",result)
    print(check["result"],counts)
