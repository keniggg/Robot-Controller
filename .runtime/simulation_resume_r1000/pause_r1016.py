import datetime,hashlib,io,json,os,subprocess,sys,tarfile,zipfile
from pathlib import Path
from html import escape
import xml.etree.ElementTree as ET
W=Path.cwd();sys.path.insert(0,str(W))
from simulation_validation.evidence import reference,write_new
from simulation_validation.isolation import _storage
from simulation_validation.gpu_session_service import BROKER,DISPATCH,unit_info,stop_owned
from simulation_validation.gpu_wire import atom
C=Path('/home/zhuyupei/ssd_data/实验记录/Robot-Controller/maintenance/simulation_supplement_completion_20261109T041430Z');out=C/'pause_r1016';storage,binding=_storage(out,'ssd');out.mkdir();at=datetime.datetime.now(datetime.timezone.utc).isoformat()
write_new(out/'request.json',dict(at_utc=at,user_request='先暂停',resume_requires_user=True))
pause=C/'checkpoint/PAUSED.json';(out/'previous_control_state.json').write_bytes(pause.read_bytes());atom(pause,dict(user_paused=True,resume_requires_user=True,at_utc=at,reason='explicit_user_pause',request=reference(out/'request.json')))
actions=[];errors=[]
for unit,owner in [('simulation-render-data-r1004.service',str(C/'render_task_r1004/session.json')),('simulation-gpu-render-task-r1005.service',str(C/'link_r1003/experiments/gpu_render_task_r1005')),('simulation-load-r1006.service',str(W/'.runtime/simulation_resume_r1000/load_r1006.py'))]:
 before=unit_info(unit)
 try:
  if before.get('ActiveState') in ('active','activating','deactivating'):
   assert owner in before.get('ExecStart','');subprocess.run(['systemctl','--user','stop',unit],check=True,timeout=20)
 except Exception as exc:errors.append(dict(unit=unit,error=repr(exc)))
 actions.append(dict(unit=unit,before=before,after=unit_info(unit)))
for unit in [DISPATCH,BROKER]:
 before=unit_info(unit)
 try:stop_owned(unit,C/'link_r1003/session.json')
 except Exception as exc:errors.append(dict(unit=unit,error=repr(exc)))
 actions.append(dict(unit=unit,before=before,after=unit_info(unit)))
remaining=[x['unit'] for x in actions if x['after'].get('ActiveState') in ('active','activating','deactivating')]
write_new(out/'receipt.json',dict(at_utc=at,user_paused=True,resume_requires_user=True,pause_complete=not remaining and not errors,remaining=remaining,errors=errors,actions=actions,viewer=unit_info('simulation-resident-display-r993.service'),windows_watchers_untouched=True,storage_binding=binding))
notes='''已按“先暂停”保存，等待用户明确恢复。

本轮R1001的59项连接检查通过。仅改变Ubuntu /session响应的连接关闭交接；四份Windows源码未变。R1003 CUDA与R1004 R3实际注册，完整任务R1005启动，3段实际补视动作均通过到位与停止速度检查；共33,859个mj_step、67.718秒仿真。随后原算法到位复核以OBSERVE_RETURN_ACTUATION_UNCONFIRMED拒绝，未进入新视角配准/重规划与闭合。此次没有触发原仿真适配器3秒管道超时。真实输入、轨迹、失败和来源均保留，审查见runtime_review_r1008/results.json。

R1010对冻结命令/反馈重放原C++确认器，逐条状态零不一致；把尾段写入标记改成普通自动流式仍复现。最后重探测仅Joint3达到累计指令阈值；实际剩余需求小于该阈值，随后微小位移达不到测量响应阈值，已确认状态被撤销。R1011声明隔离候选：仅在已有确认时，重新探测先要求仍有足量同向需求；初次确认、活动探测期限、反馈时效和阈值不变。R1012同记录候选重放保持确认，9项故障/边界对照通过。这些是原确认逻辑的记录重放证据，不是完整物理任务通过，也不代表实机验收。

候选已通过显式--actuation-response-candidate选项接入独立物理时钟阶段，默认仍用原头文件，生产源码未改。R1014接线回归共27项：26通过、1失败。失败在test_original_sdk_codec_precedes_write_and_receipt_requires_actual_decoded_values，夹具用__new__构造VirtualExecution但缺少curve_start，next_command抛AttributeError。失败原样保留，尚未修复或复验；候选尚未运行新的完整世界任务。当前冻结来源source_manifest_r1014.json。

用户要求的控制变量与时间审计表在time_domains_r1007/TIME_DOMAINS.md；3秒图调用、8秒原生交接、55秒启动等待属于仿真适配层，合理性仍须检验。完整链路与实时性能分别验收；速度、接触、反馈和几何规则不以超时替代。

SSD余量约6.6GiB。四批已关闭记录的无损硬链接计划closed_depth_dedup_r1015/plan.json已生成，预计仅可释放约0.067GiB；未执行合并，未删除任何记录。下次完整任务仍须满足空间预算。

恢复后先修复/核验缺字段测试夹具，保留当前失败并只重跑受影响组；确认候选范围与必要负例，再冻结一次固定场景实际任务。不要复用已关闭会话。若空间不足，先按既有规则审核有限记录，不跨盘回退。完整补视至实际世界受力闭合仍未通过；不抬升、不连接硬件。
'''
(out/'PROGRESS.md').write_text(notes)
files=[]
for name in ['render_broker.py','test_render_discovery_connection.py','actuation_response_candidate.py','test_actuation_response_candidate.py','a_physics_run.py','a_physics_worker.py','production_sensor_graph.py','virtual_feedback.py','virtual_feedback_contract.cpp','test_virtual_feedback.py','virtual_execution.py']:
 files.append(W/'simulation_validation'/name)
files.extend(sorted((W/'.runtime/simulation_resume_r1000').glob('*')))
files=[p for p in files if p.is_file()];expected={str(p.relative_to(W)):reference(p)['sha256'] for p in files};archive=out/'recovery.tar.gz'
with tarfile.open(archive,'x:gz') as z:
 for p in files:z.add(p,arcname=str(p.relative_to(W)),recursive=False)
with tarfile.open(archive) as z:assert {m.name:hashlib.sha256(z.extractfile(m).read()).hexdigest() for m in z.getmembers()}==expected
write_new(out/'recovery.json',dict(archive=reference(archive),members=expected,readback_verified=True,source_manifest=reference(C/'source_manifest_r1014.json')))
write_new(C/'checkpoint/PROGRESS_R1016.json',dict(at_utc=at,user_paused=True,status='explicit_pause; candidate record replay passed, wiring regression has one unresolved fixture failure; no candidate world task',pause=reference(out/'receipt.json'),progress=reference(out/'PROGRESS.md'),recovery=reference(out/'recovery.json'),last_world=reference(C/'runtime_review_r1008/results.json'),candidate_checks=reference(C/'actuation_candidate_checks_r1012/results.json'),wiring_checks=reference(C/'actuation_wiring_checks_r1014/results.json'),simulation_phase_success=False,world_closure_completed=False,lift_tested=False))
root=C.parents[1];word=root/'文档/实验运行日志.docx';index=root/'文档/问题回溯索引.md';wb=word.read_bytes();ib=index.read_bytes();(out/'before.docx').write_bytes(wb);(out/'before_index.md').write_bytes(ib)
with zipfile.ZipFile(io.BytesIO(wb)) as z:members=[(i,z.read(i.filename)) for i in z.infolist()]
doc=dict((i.filename,b) for i,b in members)['word/document.xml'].decode();pos=doc.rfind('<w:sectPr');pos=pos if pos>=0 else doc.rfind('</w:body>');assert pos>=0
entry='R1016 '+at+'。'+notes;doc=doc[:pos]+'<w:p><w:r><w:t xml:space="preserve">'+escape(entry)+'</w:t></w:r></w:p>'+doc[pos:];ET.fromstring(doc);tmp=out/'updated.docx'
with zipfile.ZipFile(tmp,'x') as z:
 for i,b in members:z.writestr(i,doc.encode() if i.filename=='word/document.xml' else b)
with zipfile.ZipFile(tmp) as z:assert z.testzip() is None
assert word.read_bytes()==wb;os.replace(tmp,word);tmp=out/'updated_index.md';tmp.write_bytes(ib+('\n\n'+entry+'\n').encode());assert index.read_bytes()==ib;os.replace(tmp,index)
with (C/'checkpoint/CURRENT_PROGRESS.md').open('a') as f:f.write('\n\nR1016：用户明确暂停。完整补视3段运动通过；新阻断与原确认器重放、隔离候选和未通过的接线夹具检查均已保存。等待明确恢复。\n')
storage.validate(out,expected=binding);print(json.dumps(dict(pause_complete=not remaining and not errors,remaining=remaining,errors=errors,recovery_readback_verified=True),ensure_ascii=False))
