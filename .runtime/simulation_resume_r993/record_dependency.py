"""Seal the zero-step startup result and its later real CUDA readiness."""
import io,json,os,sys,time,zipfile
from html import escape
from pathlib import Path
import xml.etree.ElementTree as ET
W=Path('/home/zhuyupei/alicia_wa_full/.worktrees/protocol-v3-upgrade');sys.path.insert(0,str(W))
from simulation_validation.evidence import reference,write_new
from simulation_validation.isolation import _storage
from simulation_validation.gpu_session_service import status
C=Path('/home/zhuyupei/ssd_data/实验记录/Robot-Controller/maintenance/simulation_supplement_completion_20261109T041430Z')
out=C/'dependency_review_r998';storage,binding=_storage(out,'ssd');out.mkdir()
launch=C/'gpu_render_task_r994';link=C/'link_r995';render=C/'render_task_r996'
not_ready=json.loads((launch/'dependency_not_ready.json').read_bytes())
assert not_ready['task_started'] is False and not (launch/'start.json').exists()
assert not (link/'experiments/gpu_render_task_r997').exists()
events=[json.loads(s) for s in (link/'broker/events.jsonl').read_text().splitlines()]
ready=json.loads((link/'broker/ready.json').read_bytes())
registered=next(x for x in events if x['event']=='worker_registered')
roundtrip=link/'registration_dispatch/results.json';assert json.loads(roundtrip.read_bytes())['status']=='ROUNDTRIP_PASSED'
report=json.loads(Path(json.loads(roundtrip.read_bytes())['qualifier']['path']).read_bytes())
renderer=json.loads((render/'broker/worker_status.json').read_bytes())
cuda=status();worker=cuda.get('worker',{})
write_new(out/'results.json',dict(at_utc_ns=time.time_ns(),classification='zero_physical_steps_startup_dependency_wait_elapsed_then_cuda_registered',complete_task_entries=0,physics_started=False,world_closure_completed=False,launcher_result=reference(launch/'dependency_not_ready.json'),startup_wait_sec=55,cuda_actual_registration_delay_sec=(registered['utc_ns']-ready['started_utc_ns'])/1e9,cuda_worker_fresh=cuda.get('worker_fresh',False),cuda_worker_id=worker.get('worker_id'),cuda_session_id=worker.get('session_id'),cuda_roundtrip=reference(roundtrip),cuda_inference_ms=report['performance']['inference_ms'],cuda_transport_total_ms=report['transport_ms'],cuda_candidate_count=report['candidate_count'],render_status=renderer,renderer_registered=bool((render/'broker/worker_registration.json').exists()),renderer_failure_cause_known=False,prior_world_blocker=reference(C/'runtime_review_r983/results.json'),prior_world_internal_watchdog_real_sec=3,prior_world_root_cause_confirmed=False,original_gate_changes=False,new_source_changes=False,automatic_retry=False,hardware_connected=False,lift_tested=False,storage_binding=binding))
text='R998：用户恢复后，R994启动入口等待55秒未见双worker就绪，零物理步退出，未启动R997。随后CUDA实际注册，用时约%.3f秒，并通过历史帧真实GPU往返（推理%.3f毫秒、往返%.3f毫秒）；R3仍未注册，正在请求Windows端本地错误证据。原R979的Ubuntu内部update三秒超时与此启动等待分别记录，根因尚未确认。源码未变，旧五小时时限不复用，任务未暂停。'%((registered['utc_ns']-ready['started_utc_ns'])/1e9,report['performance']['inference_ms'],report['transport_ms'])
(out/'PROGRESS.md').write_text(text+'\n\n下一步：先确认R3实际初始化/注册原因。保持旧失败与本轮零步启动证据；依赖就绪后预先冻结新的有限启动，核验剩余真实会话预算，不复用失败会话、不放宽原三秒内部看门狗。\n')
root=C.parents[1];word=root/'文档/实验运行日志.docx';index=root/'文档/问题回溯索引.md';wb=word.read_bytes();ib=index.read_bytes()
(out/'before.docx').write_bytes(wb);(out/'before_index.md').write_bytes(ib)
with zipfile.ZipFile(io.BytesIO(wb)) as z:members=[(i,z.read(i.filename)) for i in z.infolist()]
doc=dict((i.filename,b) for i,b in members)['word/document.xml'].decode();pos=doc.rfind('<w:sectPr');pos=pos if pos>=0 else doc.rfind('</w:body>');assert pos>=0
doc=doc[:pos]+'<w:p><w:r><w:t xml:space="preserve">'+escape(text)+'</w:t></w:r></w:p>'+doc[pos:];ET.fromstring(doc)
tmp=out/'updated.docx'
with zipfile.ZipFile(tmp,'x') as z:
 for i,b in members:z.writestr(i,doc.encode() if i.filename=='word/document.xml' else b)
with zipfile.ZipFile(tmp) as z:assert z.testzip() is None
assert word.read_bytes()==wb;os.replace(tmp,word)
tmp=out/'updated_index.md';tmp.write_bytes(ib+('\n\n'+text+'\n').encode());assert index.read_bytes()==ib;os.replace(tmp,index)
with (C/'checkpoint/CURRENT_PROGRESS.md').open('a') as f:f.write('\n\n'+text+'\n')
write_new(C/'checkpoint/PROGRESS_R998.json',dict(at_utc_ns=time.time_ns(),user_paused=False,status='awaiting_R3_registration_diagnostics; no world task started',review=reference(out/'results.json'),resume=reference(C/'resume_r993/authorization.json'),simulation_phase_success=False,world_closure_completed=False,lift_tested=False))
(out/'helper.py').write_bytes(Path(__file__).read_bytes());storage.validate(out,expected=binding)
print('R998 zero-step result, late CUDA readiness and separate remaining blocker saved')
