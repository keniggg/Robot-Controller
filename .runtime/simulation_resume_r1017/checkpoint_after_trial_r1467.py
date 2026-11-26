"""Save the completed bounded trial and next evidence gap without pausing."""
import json,sys
from pathlib import Path
from datetime import datetime,timezone
W=Path('/home/zhuyupei/alicia_wa_full/.worktrees/protocol-v3-upgrade');sys.path.insert(0,str(W))
from simulation_validation.evidence import reference,write_new
from simulation_validation.isolation import _storage
C=Path('/home/zhuyupei/ssd_data/实验记录/Robot-Controller/maintenance/simulation_supplement_completion_20261109T041430Z')
out=C/'checkpoint_r1467';assert not out.exists();storage,binding=_storage(out,'ssd');out.mkdir()
review=json.loads((C/'runtime_review_r1465/results.json').read_bytes())
assert review['cleanup_complete'] and not review['simulation_phase_success']
refs={k:reference(C/v) for k,v in dict(resume='resume_r1449/authorization.json',source='source_manifest_r1444.json',
 trial_plan='sensor_codec_full_plan_r1460/criteria.json',budget='sensor_codec_absolute_budget_plan_r1460/criteria.json',
 review='runtime_review_r1465/results.json',load='performance_r1466/results.json',observer_component='arrival_capture_checks_r1459/results.json',
 prior_complete_phases='checkpoint_r1421/PROGRESS.json').items()}
state=dict(schema=1,at_utc=datetime.now(timezone.utc).isoformat(),references=refs,user_paused=False,
 physical_trial_entries_this_resume=1,physical_steps=34268,simulation_time_sec=68.536,physics_wall_sec=342.30550298099934,
 actual_rgbd_frames=1029,phase_passed=False,closure_completed=False,original_result=review['original_task_result'],
 cleanup_complete=True,checks_passed=sum(review['checks'].values()),checks_total=len(review['checks']),
 exact_arrival_masks_unavailable=True,next_work='bounded default-off exact arrival/source-freeze observation; preserve current physical and identity gates',
 observer_applied=False,cpu_proposal_applied=False,automatic_retry=False,hardware_connected=False,lift_tested=False,
 storage_binding=binding,helper=reference(__file__))
write_new(out/'PROGRESS.json',state)
(out/'PROGRESS.md').write_text('本轮已恢复并完成一次有限完整任务试验，结果为未通过。\n\n'
 '真实MuJoCo 34268步、68.536秒仿真、342.306秒真实任务时间、1029帧。两段bootstrap运动及正式33.6247秒补视轨迹均通过实际到位与停止速度检查；补视后的28个不同源帧持续外观身份拒绝，最终6秒源时间资格窗口退出，未下降或闭合。上层MOVE_PREGRASP文字不等于实际预抓取运动。\n\n'
 '颜色距离0.5381565超过原0.4；参考ORB关键点0，无法提出H。旧HOMOGRAPHY_SOURCE_BINDING_MISMATCH标签不足以证明源错绑。共同测量表面字段缺失；源码吞掉MeasuredFaceUnavailable具体原因。参考frame395位于深度缺测窗口内，但尚不能据此认定因果。已有录制mask不匹配实际摘要，不能用近似输入冒充原样复现。\n\n'
 '原29验收保持，加记录无损检查共30项，本轮13项通过、其余未完成或拒绝，完整阶段不通过。CUDA/R5无传输失败、记录无损检查通过；未触发12GiB新增/20GiB余量停止线。旧1446相对体积门槛失败保留；不报告完整任务提速。之前A/B补视至闭合通过记录仍保留在原source1403下。\n\n'
 '到位观察器组件修正夹具后12/12通过，运行代码未改且未接线。CPU2/4/2候选仅准备；优先补齐实际freeze/arrival调用输入与异常记录，再用有界对照定位身份问题。当前任务与数据服务已清理，显示保留；用户未要求暂停，未新增定时截止，无自动重试、无真机或抬升。\n',encoding='utf-8')
Path('/tmp/simulation_current_checkpoint_path').write_text(str(out)+'\n')
storage.validate(out,expected=binding);print(str(out/'PROGRESS.md'))
