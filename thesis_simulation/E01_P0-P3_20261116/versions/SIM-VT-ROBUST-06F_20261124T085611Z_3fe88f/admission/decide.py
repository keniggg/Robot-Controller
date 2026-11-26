"""Join authenticated numerical, finite-graph and fail-closed software evidence.
This program only emits a review document. It has no control transport or simulator import.
"""
import math,sys,json
from pathlib import Path
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'audit'))
from common import *
def main():
    file=lambda name:get(ROOT/name)
    inc='strip5_branch_bound/full_inclusion.json';coeff='roundoff_joint_bounds/joint_coefficient_error.json'
    transfer='implicitfast_error/native_transfer.json';newton='implicitfast_error/native_newton_recheck.json'
    pre='single_axis_preflight/receipt.json';watch='watchdog/receipt.json';domain='terminal_invariance/domain_limits.json'
    finite='prefix_rebinding/finite_comparison.json';sc='prefix_rebinding/alternative_subcases.csv';gp='prefix_rebinding/alternative_groups.csv'
    h=lambda name:digest(ROOT/name)
    old=lambda k,p:'audit/originals/'+PARENTS[k].name+'/'+p
    fr=file(finite);fc=file(inc);native=file(pre);wd=file(watch);t=file(transfer);n=file(newton)
    m=file(coeff);rr=fc['radii'][0]
    assert fc['coefficient_source_sha256']==h(coeff)==n['coefficient_source']==file('terminal_invariance/independent_regression.json')['bound_sha256']
    assert not file('terminal_invariance/independent_regression.json')['component_violations']
    assert fc['native_transfer_sha256']==h(transfer) and fc['closed_cells_sha256']==h('strip5_branch_bound/strip5_cells.csv')
    for name,v in t['sources'].items():
        assert digest(VERS/name)==v,name
    assert rr['radius_den']==32 and rr['whole_native_inclusion'] and rr['C_unresolved']==0 and rr['A_W_squared_upper']<rr['A_W_squared_budget_lower'] and rr['B_P_norm_upper']<1/32
    assert t['all_warmstart_inputs'] and t['native_coefficient_condition_verified'] and t['upstream_real_acceleration_caps_verified'] and t['native_finite_newton_all_exits_included']
    assert file(domain)['all'] and all(r['pass_check']=='True' for r in rows(ROOT/'terminal_invariance/domain_limits.csv'))
    assert native['identity']['terminal_set_hash']==fr['candidate32_identity']==file('terminal_invariance/strip5_full_domain.json')['terminal_set_hash']
    assert native['identity']['bench_path_hash']==fr['source_reference_sha256']
    assert native['identity']['model_hash']==fc['model_identity'] and fc['abi_identity']==file('native_launcher_06f/build_receipt.json')['library_sha256']
    for k in ['model_hash','scene_hash','initial_state_hash','equilibrium_hash','local_domain_hash','terminal_set_hash','bench_path_hash','stop_owner_hash']:
        ids=file('native_launcher_06f/identity_receipt.json');assert ids['identities'][k]==ids['predecessor_identities'][k]
    assert native['restored_slots']==108==native['primary_after_sibling_forward_same_bits'] and native['actual_fcl_checked_pairs']==85 and native['collisions']==0
    assert wd['stored_outcomes']==wd['consumed_one_shot'] and wd['whole_trial_closed'] and wd['recovered_native_worker_on_parent_death']
    fault=[r for p in ('fault_injection/math_cases.csv','single_axis_preflight/faults.csv') for r in rows(ROOT/p)]
    assert {int(r['id']) for r in fault}==set(range(1,41))
    for r in fault:assert r['passed']=='True' and h(r['source'])==r['source_sha256'],r['test']
    table('fault_injection/all_assertions.csv',sorted(fault,key=lambda r:int(r['id'])))
    put('fault_injection/receipt.json',dict(assertions=len(fault),distinct_categories=len({r['id'] for r in fault}),native_software=len(rows(ROOT/'single_axis_preflight/faults.csv')),math_software=len(rows(ROOT/'fault_injection/math_cases.csv')),all_passed=True,hardware=0,physical_trials=0))
    subs=[r for r in rows(ROOT/sc) if r['radius_denominator']=='32'];groups=[r for r in rows(ROOT/gp) if r['radius_denominator']=='32']
    assert len(subs)==986 and len({(r['prefix'],r['last_reference_row'],r['offset']) for r in subs})==986
    assert all(r['finite']=='True' and abs(float(r['finite_end_s'])-float(r['qualified_hold_start_s'])-.2)<1e-12 for r in subs)
    cert=h(inc);pol=fr['policy_sha256'];pid=native['identity']['bench_path_hash']
    for name,values in [('986_inflight',subs),('493_timing',[r for r in groups if r['kind']=='branches']),('247_prefix',[r for r in groups if r['kind']=='prefixes'])]:
        assert len(values)==int(name.split('_')[0]) and all(r['finite']=='True' for r in values)
        table('prefix_rebinding/'+name+'.csv',[dict(**r,terminal_proof_sha256=cert,path_sha256=pid,policy_sha256=pol,finite_and_same_fiber_invariance=True) for r in values])
    put('prefix_rebinding/final_binding.json',dict(radius='1/32',old_finite=fr['rows'][0],source_terminal_sha256=native['identity']['terminal_set_hash'],proof_sha256=cert,unchanged_STOP_owner=native['identity']['stop_owner_hash'],
        semantics='per listed state, fixed reference after STOP. The current frozen owner preserves the original eight values, at most one hypothetical edge begins before STOP. Invariance is conditional on the identical native map and fixed reference.',complete_prefixes=247,complete_ref_timings=493,complete_inflight=986,
        inherited_finite_edges=True,actual_06f_physical_edges=0,full_geometry_lower_m=fr['geometry_lower_m'],same_row_terminal_diameter_and_quiet_bound_checked=h(domain),
        qualified_drift_max_by_axis=[max(json.loads(r['hold_drift_by_axis'])[i] for r in subs) for i in range(8)]))
    b='prefix_rebinding/final_binding.json'
    rowspec=[
    ('A','完整初态','108 槽恢复、主副本读回一致',[pre,'single_axis_preflight/restoration_108.csv']),
    ('B','静态平衡点','沿用本台架补偿根和原生舍入残余',[old('C','equilibrium/root_certificate.json'),old('C','equilibrium/bound_candidate.json'),pre]),
    ('C','连续几何','85 对，局部域净距下界 43.488100 mm',[old('C','geometry_binding/geometry_proof.json'),domain,'single_axis_preflight/static_fcl_comparison.csv']),
    ('D','原生离散更新','冻结 2 ms 分支、同点系数、有限 Newton、隐式求解和写回',[coeff,newton,transfer,'implicitfast_error/implicit_tail_receipt.json']),
    ('E','浮点终端全域包含','24 维 A_R/32，7 空带；第 5 带 32 叶未决为零',[inc,'strip5_branch_bound/strip5_cells.csv','crb_analysis/native_abi_audit.json']),
    ('F','停止可达集','有限前段入集并接续同一冻结参考的不变尾部',[b,domain,inc]),
    ('G','停止前缀','247/247 同图前缀',[b,'prefix_rebinding/247_prefix.csv']),
    ('H','参考时序','493/493 同图时序',[b,'prefix_rebinding/493_timing.csv']),
    ('I','在途组合','986/986 同图组合，[0,1] 个在途边',[b,'prefix_rebinding/986_inflight.csv']),
    ('J','八路停稳','沿用八轴及双指共差模诊断，驻留 0.200 s',[b,old('D','settling_criteria/policy.json'),domain]),
    ('K','附加保持','同图完成额外 0.200 s 保持，最迟冻结后 0.734 s',[b,sc]),
    ('L','墙钟看门狗','同机单调时钟、超时和父进程失联关闭',[watch,'watchdog/monitor_death.json']),
    ('M','八路所有权','独占票据、STOP 锁存、旧票拒绝；零运动原生边为零',[pre,'native_launcher_06f/ownership.py','fault_injection/receipt.json']),
    ('N','模型与路径身份','十项身份和原生 ABI 已核对',['native_launcher_06f/identity_receipt.json','native_launcher_06f/build_receipt.json','single_axis_preflight/identities_10.csv']),
    ('O','异常退出','一次性票据消耗，崩溃及写盘异常关闭',[watch,'single_axis_preflight/faults.csv'])]
    table('admission/matrix.csv',[dict(id=i,obligation=name,status='PASS',scope=txt,evidence=json.dumps({p:h(p) for p in paths},ensure_ascii=False)) for i,name,txt,paths in rowspec])
    zeros={x:0 for x in ('native_steps','simulation_seconds','physical_trials','actuator_dispatch','hardware','ROS_motion','RGBD_exposures','YOLO_forwards','renders','training','carton_contacts','gripper_closure_trials','method_B_motion')}
    decision=dict(review='APPLICATION_READY_ONLY',current_version=ROOT.name,scope='J1-only local bench; terminal inclusion at fixed reference in the frozen ABI; software checks in zero-step mode',matrix_sha256=h('admission/matrix.csv'),passed=15,total=15,formal_motion_allowed=False,permitted_native_steps=0,permitted_simulation_seconds=0,permitted_actuator_dispatch=0,permitted_hardware=0,
        future_application='Requires separate review of an isolated future single-axis first-integration experiment, numerical/runtime fingerprint, trace, independent STOP authority and explicitly granted budget. No reusable ticket issued here.',
        ordinary_linux_worst_wall_latency=None,measured_dynamic_braking=None,formal_M0_M6='HOLD',C0_C4='HOLD',actual= zeros)
    put('admission/decision.json',decision)
    print('15/15 offline review; qualified to submit application only')
if __name__=='__main__':main()
