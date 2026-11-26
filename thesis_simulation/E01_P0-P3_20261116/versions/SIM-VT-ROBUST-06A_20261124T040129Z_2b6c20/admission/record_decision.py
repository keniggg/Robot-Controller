"""Bind the observed software refusal and the zero budget to the actual archived gate decision."""
import hashlib
import json
import shutil
import sys
import time
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / 'controller_integration'))
from native_port import GuardFailure, verify_native_permission

def write(rel, val):
    with (ROOT / rel).open('x', encoding='utf-8') as f:
        json.dump(val, f, ensure_ascii=False, indent=2)
        f.write('\n')

def main():
    gate = ROOT / 'admission/first_integration.json'
    decision = json.loads(gate.read_bytes())
    signature = hashlib.sha256(gate.read_bytes()).hexdigest()
    identities = dict(decision['hashes'], trial_id=None)
    assert decision['first_integration'] == 'BLOCKED' and decision['max_steps'] == 0
    exercises = []
    for incoming, expected in [(signature, 'integration_blocked'), ('0'*64, 'no_bound_admission')]:
        try:
            verify_native_permission(identities, incoming, time.monotonic_ns())
        except GuardFailure as error:
            assert str(error) == expected
            exercises.append(dict(incoming_digest=incoming, rejection=str(error)))
        else:
            raise AssertionError('Gate unexpectedly accepted a denied study')
    write('admission/native_denial.json', dict(gate_sha256=signature, checks=exercises,
          entry='native_port.verify_native_permission', writer_constructed=False, physics_steps=0))
    sample = (ROOT/decision['native_sample_evidence']).parent/'native_sample'
    measurement_bytes = {f.name: f.stat().st_size for f in [sample/'boundary.jsonl', sample/'fcl_00000000.json']}
    write('admission/试验预算与停机条件.json', dict(status='BLOCKED', gate_sha256=signature,
          permitted_native_steps=0, permitted_simulation_seconds=0.0, approved_dynamic_wall_timeout_s=None,
          approved_dynamic_hold_duration_s=None, approved_trial_storage_bytes=None, approved_dynamic_trials=0,
          no_retry=True, sample_sizes_bytes=measurement_bytes, reference_only_storage_estimate_247_boundaries_bytes=247*sum(measurement_bytes.values()),
          estimate_scope='按一次真实静态边界行与85配对文件长度外推；另有其他记录开销，实际停稳与保持长度未知。',
          available_bytes_at_review=shutil.disk_usage(ROOT).free, simulation_grid_s=.002,
          geometric_candidate_reference_seconds=.492, geometric_reference_intervals=246,
          only_acceptable_success='未来另行审查并执行时，每一已许可阶段都有合法输出，两组实际停稳并在合格的保持窗内通过。',
          stop_triggers=['禁止配对发生碰撞或位置越限','局部域越界、所需动态净距不足、停止可达集界失效',
                         '任一轴反馈丢失或过期、时序不连续、FCL缺对或采样身份错步',
                         '模型、场景、起点、路径或参考所有者改变','冻结向量不一致或旧租约被重放',
                         '保持期间复动、漂移或停稳依据失效','数值异常、记录中断、存储或看门狗故障、预算耗尽'],
          behavior='先锁存并封住旧指令；不具备继续积分所需条件时立即终止隔离运行，保留失败，不自动重启。',
          clock_domains='仿真时刻由已执行步与模型时钟给出；墙钟使用进程单调时钟。看门狗软件测试的超时只适用于测试进程。',
          missing_bounds=['原生离散停止包络','八路实际停稳与有限保持','对应的正积分预算和动态墙钟时限']))
    metrics=('tracking_error8','velocity8','acceleration8','request_to_accept_wall_s','accept_to_freeze_wall_s','freeze_to_arm_settled_s',
             'freeze_to_finger_settled_s','request_to_all_settled_s','max_joint_displacement','max_Link6_origin_displacement_m',
             'max_Link8_surface_displacement_m','extra_left_right_closure_m','min_clearance_during_stop_m','hold_drift','actual_vs_predicted_stop_envelope')
    write('dynamic_trials/未启动回执.json', dict(status='NOT_STARTED', decision_sha256=signature, trial_id=None,
          reason='C 与 N 阻断，D 与 O 部分满足。未产生物理试次及对应的实际输出。',
          actual=dict(physics_steps=0,simulation_time_advanced_s=0,native_control_dispatch=0,physical_trials=0,
                      independent_physical_groups=0,hardware_connections=0,ROS_motion_nodes_started=0,carton_contacts=0,
                      RGBD_exposures=0,YOLO_forwards=0), dynamic_measurements={k:None for k in metrics},
          method_B='NOT_STARTED', M0_M6='HOLD'))
    print('Native permit guard refused the signed BLOCKED record and an invalid digest.')
if __name__=='__main__': main()
