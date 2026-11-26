"""Seal the blocked attempt and passive current state; no control services."""
import hashlib
import json
from pathlib import Path
import sys
import time

import rospy
from actionlib_msgs.msg import GoalStatusArray
from std_msgs.msg import Bool, Header
from alicia_d_driver.msg import PhysicalReferenceState
from alicia_flexible_grasp_supervisor.msg import GraspState

stage = Path(__file__).resolve().parent
plan = json.loads((stage / 'plan.json').read_text())
out = Path(plan['out'])
work = Path('/home/zhuyupei/alicia_wa_full/.worktrees/protocol-v3-upgrade')
sys.path.insert(0, str(work / 'tools'))
from experiment_storage import select
identity = select('ssd', config_path=work / '.runtime/experiment_storage.json').validate(out)
assert identity['filesystem_uuid'] == '32eb02e3-31f1-42c4-9b1a-6af81f5751e3'
assert not (out / 'grasp_dispatch.json').exists()
rospy.init_node('seal_blocked_grasp_outcome', anonymous=True, disable_rosout=True)
report = dict(run_id=plan['run_id'], user_instruction=plan['text'], recorded_unix_ns=time.time_ns(),
              result='not_dispatched_reference_recovery_rejected', physical_grasp_started=False,
              grasp_start_service_called=False, new_arm_action_submitted=False,
              descent_or_closure_or_lift_executed=False, disable_command_sent=False,
              production_source_modified=False, candidate_deployed=False,
              accepted_joint_span_during_instrumented_recovery_rad=0.,
              known_prior_failure='Gen8 REFERENCE_ARM_INVALID remains unexplained by this recovery finding',
              storage_identity=identity)
report['current'] = {}
try:
    manual = rospy.wait_for_message('/gui/joint_direct_mode', Bool, timeout=3)
    task = rospy.wait_for_message('/grasp/state', GraspState, timeout=3)
    epoch = rospy.wait_for_message('/alicia_d/control_reference_epoch', Header, timeout=3)
    report['current'].update(gui_manual=manual.data,
        gui_manual_publisher=manual._connection_header.get('callerid'),
        manual_parameter=rospy.get_param('/gui/joint_direct_mode'),
        task_active=task.active, task_publisher=task._connection_header.get('callerid'),
        epoch_ns=epoch.stamp.to_nsec())
    for topic in ('/alicia_d/physical_reference_state', '/bessica_d_hw_interface/physical_reference_state'):
        s = rospy.wait_for_message(topic, PhysicalReferenceState, timeout=3)
        report['current'][topic] = {k: getattr(s, k) for k in (
            'phase', 'code', 'evidence_valid', 'pending_complete', 'stationary',
            'manual_reference', 'output_gated', 'epoch_ns')}
        report['current'][topic]['stamp_ns'] = s.header.stamp.to_nsec()
    for topic in ('/alicia_controller/follow_joint_trajectory/status', '/hand_controller/follow_joint_trajectory/status'):
        s = rospy.wait_for_message(topic, GoalStatusArray, timeout=3)
        report['current'][topic] = dict(active_statuses=[g.status for g in s.status_list if g.status in (0, 1, 6, 7)])
except BaseException as exc:
    report['passive_snapshot_error'] = repr(exc)

sources = [stage / 'recovery_edge_analysis.json', stage / 'native_reproduction_result.json',
           stage / 'reproduce_redundant_hold.cpp', stage / 'review.md']
candidate = stage / 'offline_cleanup_candidate'
sources += [p for p in candidate.iterdir() if p.is_file()]
evidence = out / 'offline_recovery_evidence'
evidence.mkdir(exist_ok=False)
report['evidence'] = []
for path in sources:
    data = path.read_bytes()
    name = ('candidate_' if path.parent == candidate else '') + path.name
    target = evidence / name
    with target.open('xb') as stream:
        stream.write(data)
    digest = hashlib.sha256(data).hexdigest()
    assert hashlib.sha256(target.read_bytes()).hexdigest() == digest
    report['evidence'].append(dict(source=str(path), archived=str(target), sha256=digest))
formal = work / 'src/alicia_flexible_grasp_supervisor/scripts/motion_gateway_node.py'
report['formal_gateway_sha256'] = hashlib.sha256(formal.read_bytes()).hexdigest()
assert report['formal_gateway_sha256'] == 'ab8515aa7a7a4c5174f5408e70ab0b6a4143abe9b95bf1a5b18d45c1d273c323'
with (out / 'CURRENT_RESULT.json').open('x') as stream:
    json.dump(report, stream, ensure_ascii=False, indent=2)

summary = '''本轮新抓取尚未派发，未执行下降、闭合或抬升。

原手动同字控制引用恢复先后被拒；最后一次带短时被动记录的恢复捕获413条事件，无丢失。
重复发布的300 ms控制器参考与既有参考最大仅差2.22e-15 rad，却产生非零期望速度、加速度。
两端失败状态的controller_stamp_ns精确指向该非零导数样本，原C++静止判据要求逐轴精确为零，因而拒绝释放。
该诊断期间实测关节峰峰值为0；本轮没有调用/grasp/start，没有发送关节失能命令。

独立候选只在既有静止参考已满足原1e-12 rad目标容差、精确同SDK词和原全部实时检查时省略重复发布；保留原等待、时限和双端提交。
候选13项离线夹具通过，未修改原生合同的2项C++复现通过。离线通过不表示实机恢复或抓取通过。
正式网关源码未修改，候选未部署，当前控制端故障锁存仍在。
更早Gen8的REFERENCE_ARM_INVALID未由本次恢复故障解释，不能把两者合并成已解决。

原始回执：manual_cleanup.json、manual_cleanup_continued.json、instrumented_cleanup.json。
逐项证据、哈希和最终只读状态：CURRENT_RESULT.json与offline_recovery_evidence/。
'''
with (out / '本轮结果.md').open('x') as stream:
    stream.write(summary)
assert json.loads((out / 'CURRENT_RESULT.json').read_text()) == report
print(json.dumps(dict(path=str(out / '本轮结果.md'), result=report['result'], current=report['current']), ensure_ascii=False))
