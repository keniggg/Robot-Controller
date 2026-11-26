"""Save integrated observer readiness; no task launch or pause change."""
import json,sys
from pathlib import Path
from datetime import datetime,timezone
W=Path('/home/zhuyupei/alicia_wa_full/.worktrees/protocol-v3-upgrade');sys.path.insert(0,str(W))
from simulation_validation.evidence import reference,write_new
from simulation_validation.isolation import _storage
C=Path('/home/zhuyupei/ssd_data/实验记录/Robot-Controller/maintenance/simulation_supplement_completion_20261109T041430Z')
B=W/'.runtime/simulation_resume_r1017';out=C/'checkpoint_r1473';assert not out.exists()
control=json.loads((C/'checkpoint/PAUSED.json').read_bytes());assert not control['user_paused']
assert control['resume']==reference(C/'resume_r1449/authorization.json')
source=C/'source_manifest_r1471.json';m=json.loads(source.read_bytes())
assert all(reference(p)['sha256']==h for p,h in m['canonical_source_sha256'].items())
checks=[C/'arrival_freeze_checks_r1469/results.json',C/'arrival_wiring_checks_r1472/results.json']
assert all(json.loads(p.read_bytes())['all_passed'] for p in checks)
storage,binding=_storage(out,'ssd');out.mkdir()
write_new(out/'PROGRESS.json',dict(schema=1,at_utc=datetime.now(timezone.utc).isoformat(),user_paused=False,
    resume=control['resume'],source_manifest=reference(source),last_physical_checkpoint=reference(C/'checkpoint_r1467/PROGRESS.json'),
    source_application=reference(C/'arrival_capture_plan_r1470/application_receipt.json'),checks=[reference(p) for p in checks],
    observer_component_cases=26,actual_wiring_cases=31,observer_applied=True,observer_default_enabled=False,
    diagnosis=reference(B/'staging_resume_r1449/arrival_failure_r1464/diagnosis.json'),
    freeze_texture_review=reference(B/'staging_resume_r1449/measured_face_texture_review/REVIEW.json'),
    next_work='one separately frozen same-scene original-algorithm diagnostic trial to capture exact freeze/arrival inputs and first rejection',
    new_physical_trial_started=False,physical_trial_entries_this_resume=1,hardware_connected=False,lift_tested=False,
    automatic_retry=False,new_user_deadline=None,storage_binding=binding,helper=reference(__file__)))
(out/'PROGRESS.md').write_text('补视到位后的身份拒绝仍未解决。最近1464试验完成补视运动，但28个源帧被原外观检查拒绝，未闭合；原失败保留。\n\n'
    '已将默认关闭的原始输入观察器接入隔离仿真，来源1471。26项冻结观察器组件与31项实际接线/子进程检查分别通过；原算法、门限、模型、速度和时钟未因观察器改变。新增取证有开销，不宣称运行时序逐步等价。原production源码只读。\n\n'
    '原freeze允许空纹理/ORB描述子，所以ORB为0不能解释参考面未建立。下一步仅一次同场景取证，记录freeze实际返回或原异常、参考/到位mask、原RGB-D及匹配结果。队列溢出或未封口记取证不完整，不把它改记为物理失败或成功。既有A/B补视至双侧受力闭合通过仍属独立仿真阶段，不是真机/实时/抬升验收。\n\n'
    '当前没有新物理任务，正在冻结下一次有限诊断的启动/收尾清单。显示常驻；用户已恢复，无新定时暂停请求。\n',encoding='utf-8')
Path('/tmp/simulation_current_checkpoint_path').write_text(str(out)+'\n')
storage.validate(out,expected=binding);print(str(out/'PROGRESS.md'))
