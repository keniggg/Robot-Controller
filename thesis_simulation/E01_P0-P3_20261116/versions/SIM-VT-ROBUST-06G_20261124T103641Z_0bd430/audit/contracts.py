"""Freeze executable requirements separately from process results and from permission."""
from pathlib import Path
import hashlib
import json
ROOT=Path(__file__).resolve().parents[1]
def dump(path,obj):
    (ROOT/path).write_text(json.dumps(obj,ensure_ascii=False,indent=2)+'\n')
def read(p):
    return json.loads((ROOT/p).read_bytes())
def sha(p):
    return hashlib.sha256((ROOT/p).read_bytes()).hexdigest()
def main():
    f=read('source_inputs/freeze.json');fp=read('audit/fp_probe.json');pref=read('source_inputs/parent_watchdog_policy.json')
    assert fp['sin_offset']==f['float_env']['sin_offset'] and fp['cos_offset']==f['float_env']['cos_offset']
    assert fp['mxcsr_control_masked']==fp['rounding_mode']==0 and fp['mantissa_bits']==53 and fp['double_bytes']==8
    dump('admission/ONE_SHOT_EXECUTION_CONTRACT.json',dict(
        kind='PROPOSED_SINGLE_EDGE_NOT_AUTHORIZATION',version=ROOT.name,previous='SIM-VT-ROBUST-06F',scope='isolated J1 bench',
        identities=f['identities'],freeze_sha256=sha('source_inputs/freeze.json'),
        release_bundle='detached file inventory with original signed NATIVE ticket; no signing key available here',
        ticket_bindings=['trial_id','nonce','identities','bundle_hash','domain','reference_index','issued_at_ns','expires_at_ns','step_count','step_size'],
        proposed_steps=1,current_budget=0,proposed_dt_seconds=0.002,source_step=0,proposed_sim_times_s=[0.,.002],
        reference_index=0,reference8=f['reference'],fixed_reference_indices_zero_based=list(range(1,8)),
        fixed_finger_references_m=f['reference'][-2:],initial_108_slots=f['source_id'],
        owners=['one authorized worker','one private primary MjData','one serialization lock','one parent monitor'],
        native_authorization_issued=False,real_execution_enabled=False,automatic_retry=False,previous_goals_invalid=True,
        current_float_check=fp,future_process_float_requirement=f['float_env'],stage_rows_considered_now=[0],
        terminal=dict(P_norm_successor_upper=f['p_norm_upper'],radius=f['radius'],leaves=f['leaves'],unresolved=0,reference_row=0),
        separate_hold_diagnostic=dict(settled_dwell_s=.200,additional_hold_s=.200,model_window_s=.402),
        inherited_wallclock_policy_sha256=sha('source_inputs/parent_watchdog_policy.json'),
        monitor=dict(startup_ns=pref['startup_ns'],post_state_lock_to_exit_timeout_ns=pref['response_ns'],
                     term_grace_ns=pref['term_grace_ns'],exit_ns=pref['exit_ns'],wallclock_worst_case_proved=False),
        M0_M6='HOLD',next_step_requires_new_review=True))
    pre=[
        ('SOURCE_LOADED','在本进程的唯一主 MjData 中恢复冻结初态'),
        ('STATE_108_VERIFIED','108 个 binary64 槽逐位复核'),
        ('CTRL_READ','读主对象中的八路控制参考'),('ROW0_VERIFIED','对照冻结轨迹第 0 行'),
        ('FINGERS_VERIFIED','逐位核对 −0.02499 / +0.02499 m'),('QUEUE_EMPTY','确认待提交队列为空'),
        ('SINGLE_OWNER','确认唯一写入者及父进程仍有效'),('FP_PRE_VERIFIED','核对 CPU、库、解析地址与舍入控制位'),
        ('TIME_ZERO','核对仿真时钟 +0.0'),('PRE_SAVED','完整步前状态持久化'),
        ('PRE_FCL','同一主对象运动学与 85 对 FCL；检查全部净距为正且碰撞数为零'),
        ('PRE_REREAD_EQUAL','FCL 后独立重读，逐位对照 108 槽'),('PRE_LOCKED','持久锁定完整步前状态摘要'),
        ('CONSUMED','签名、身份与时效重验；先写销票记录并同步目录'),
        ('BUDGET_RESERVED','预算不可逆保留，重新核对状态、签名、所有权与浮点模式'),
        ('STEP_ENTER','记录唯一入口，原生层再读取销票与状态并消耗独立额度')]
    dump('pre_step_transaction/PRE_STEP_ATOMIC_TRANSACTION.json',dict(ordered_events=[{'order':i+1,'event':k,'requirement':v} for i,(k,v) in enumerate(pre)],
        freeze_sha256=sha('source_inputs/freeze.json'),source_state_sha256=f['source_id'],physical_mode_budget=0,
        cpu_memory='exclusive process/thread owner and mutex',durability='exclusive creation + fsync(file) + fsync(parent directory)',
        unknown_call_outcome='keep spent and attempted markers; never retry',simulation_time_s=0.0))
    dump('post_step_audit/POST_STEP_AUDIT_CONTRACT.json',dict(
        inputs=['pre.bin','post.bin','pre_fcl.json','post_fcl.json','fp_pre.json','fp_post.json','events.jsonl','ticket.json','CONSUMED.json','final.json',
                'trusted independent release inventory/issuer for native records','edge and nonce ledger markers','source_inputs/freeze.json'],
        state_layout='108 little-endian binary64, mjSTATE_INTEGRATION; time[0], qpos[1:9], qvel[9:17], warmstart[17:25], ctrl[25:33], remaining source slots by frozen native layout',
        state_metric='z=(x24-center(row0))/D; exact binary64-as-rational quadratic form with archived 24x24 P',
        post_required=['enter_count==return_count==1','time 0 to exact binary64 .002','same immutable reference row and finger controls','85 named geometry pairs correspond to post digest',
                       'all pairs positive','first edge q1/v1 interval membership','24D successor P-norm <= direct successor bound and radius','warmstart retained in full metric',
                       'post-FCL reread bitwise equal','unchanged FP runtime contract','stop latched; zero queued reference; exit','durable integrity check'],
        unclassified_failure='fail closed; no automatic grant/relaunch',warm_reference_role='model expected center; no invented per-axis tolerance',
        record_levels=['SOFTWARE_SUBSTITUTE_AUDIT_PASS','NATIVE_RECORDER_AUDIT_PASS','WITNESSED_NATIVE_FIRST_STEP_AUDIT_PASS'],
        actual_native_event_in_06G=False))
    zero={k:0 for k in ['mujoco_integration_steps','real_mj_step_calls','simulation_time_advanced_s','formal_trials','actuator_target_dispatches',
                      'hardware_connections','RGBD_exposures','YOLO_forwards','renderer_calls','method_B_moves','training_runs',
                      'native_authorizations_issued','native_authorizations_consumed']}
    dump('admission/STEP_BUDGET_RECEIPT.json',dict(current_budget_steps=0,current_budget_s=0,proposed_if_separately_approved_steps=1,proposed_if_separately_approved_s=0.002,
        actual=zero,simulation_test_steps_counted_as_native=0,formal_M0_M6='HOLD',
        permitted_scope_this_version='software-substitute tests and compilation only',dynamic_braking_measured=False))
    dump('phase2_data/本轮数据分类.json',dict(data_type='工程验收软件替身',new_physical_groups=0,new_sensor_exposures=0,new_training_samples=0,
        physically_measured_braking=None,physical_post_state=None,
        frozen_input='source_inputs/initial.bin',step_mock='tests/runtime_normal',
        origin_of_85_pre_distances='06F 实际静态 FCL，85对；在本轮替身中作输入',M0_M6='HOLD'))
if __name__=='__main__':main()
