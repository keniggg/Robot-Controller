"""Save and pause only the explicitly owned resumed simulation activation."""
import datetime,io,json,os,subprocess,sys,zipfile
from html import escape
from pathlib import Path
import xml.etree.ElementTree as ET
W=Path('/home/zhuyupei/alicia_wa_full/.worktrees/protocol-v3-upgrade');sys.path.insert(0,str(W))
from simulation_validation.evidence import reference,write_new
from simulation_validation.isolation import _storage
from simulation_validation.gpu_session_service import BROKER,DISPATCH,unit_info,stop_owned
from simulation_validation.gpu_wire import atom
C=Path('/home/zhuyupei/ssd_data/实验记录/Robot-Controller/maintenance/simulation_supplement_completion_20261109T041430Z')
out=C/'pause_r999';storage,binding=_storage(out,'ssd');out.mkdir()
at=datetime.datetime.now(datetime.timezone.utc).isoformat()
write_new(out/'request.json',dict(at_utc=at,user_request='先暂停',explicit_pause=True,resume_requires_user=True))
pause=C/'checkpoint/PAUSED.json';(out/'previous_control_state.json').write_bytes(pause.read_bytes())
atom(pause,dict(user_paused=True,resume_requires_user=True,reason='explicit_user_pause',at_utc=at,request=reference(out/'request.json'),new_user_deadline=None))
observed={}
for rel in ['link_r995/broker/worker_status.json','render_task_r996/broker/worker_status.json','link_r995/registration_dispatch/results.json']:
 p=C/rel
 if p.exists():
  target=out/(rel.replace('/','__'));target.write_bytes(p.read_bytes());observed[rel]=reference(target)
actions=[];errors=[]
render_unit='simulation-render-data-r996.service'
before=unit_info(render_unit)
try:
 if before.get('ActiveState') in ('active','activating','deactivating'):
  assert 'simulation_validation.render_broker' in before.get('ExecStart','') and str(C/'render_task_r996/session.json') in before['ExecStart']
  subprocess.run(['systemctl','--user','stop',render_unit],check=True,timeout=20)
except Exception as exc:errors.append(dict(unit=render_unit,error=repr(exc)))
actions.append(dict(unit=render_unit,before=before,after=unit_info(render_unit)))
for unit in [DISPATCH,BROKER]:
 before=unit_info(unit)
 try:stop_owned(unit,C/'link_r995/session.json')
 except Exception as exc:errors.append(dict(unit=unit,error=repr(exc)))
 actions.append(dict(unit=unit,before=before,after=unit_info(unit)))
task=unit_info('simulation-gpu-render-task-r997.service')
assert not (C/'gpu_render_task_r994/start.json').exists()
assert not (C/'link_r995/experiments/gpu_render_task_r997').exists()
assert task.get('ActiveState') not in ('active','activating','deactivating')
remaining=[x['unit'] for x in actions if x['after'].get('ActiveState') in ('active','activating','deactivating')]
write_new(out/'receipt.json',dict(at_utc=at,user_paused=True,resume_requires_user=True,pause_complete=not remaining and not errors,remaining=remaining,errors=errors,actions=actions,world_task_started=False,new_world_physical_steps=0,cuda_historical_roundtrip_passed=True,render_registered=False,observed=observed,resident_display=unit_info('simulation-resident-display-r993.service'),windows_watchers_untouched=True,storage_binding=binding))
note='''已按用户“先暂停”保存并暂停。此次恢复未启动新的世界物理任务（0步）；CUDA已实际注册并通过历史帧往返，R3在注册前出现用户回报的 RemoteDisconnected，0帧。Ubuntu服务端5秒空闲连接与Windows取得会话后才初始化OpenGL、复用连接的组合是待验证假设，尚未复现或修复，不可记为已查明根因。

用户最新方法要求：仿真用于给源码排错，源码中的超时和耦合交接也须接受合理性检验。采用控制变量法，优先快速走通完整补视至受力闭合流程，将流程正确性与实时性能分开。后续方案须明确每个超时的来源、时钟域、保护目标和证据；冻结同一场景、输入与种子，一次只改一个因素，保留对照和所有失败。该方向已记录，尚未实施新的实验。

需纠正此前表述：graph_process.py 的3秒管道看门狗属于仿真适配层，并不是生产源码本来就有的3秒抓取截止。55秒依赖等待也属于实验启动器。不能将这两项称为已经证明合理的原算法门限。生产源码等待、消息时效、执行反馈和适配层资源截止须分别审计；超时是症状，R979内部阻塞根因仍待真实栈定位。

当前完整补视至世界双侧受力闭合仍未通过。最远R957完成实际补视、到位后的新RGB-D、配准和重规划，预测组件至闭合通过；实际预抓取/下降/世界闭合尚未完成。当前源码仍为source_manifest_r988冻结版本；本次仅新增恢复/记录启动脚本，未修改生产或仿真算法源码。未抬升、未连接硬件、未接受实时性能。

所属CUDA/R3数据服务已请求停止；以receipt.json实查结果为准。保留常驻查看器及Windows监听进程。等待用户明确恢复，不复用过期五小时期限或失败会话。
'''
(out/'PROGRESS.md').write_text(note)
write_new(C/'checkpoint/PROGRESS_R999.json',dict(at_utc=at,user_paused=True,status='explicit_user_pause; controlled-variable strategy recorded, not yet executed',pause=reference(out/'receipt.json'),progress=reference(out/'PROGRESS.md'),latest_dependency_review=reference(C/'dependency_review_r998/results.json'),source_manifest=reference(C/'source_manifest_r988.json'),simulation_phase_success=False,world_closure_completed=False,lift_tested=False))
root=C.parents[1];word=root/'文档/实验运行日志.docx';index=root/'文档/问题回溯索引.md';wb=word.read_bytes();ib=index.read_bytes()
(out/'before.docx').write_bytes(wb);(out/'before_index.md').write_bytes(ib)
with zipfile.ZipFile(io.BytesIO(wb)) as z:members=[(i,z.read(i.filename)) for i in z.infolist()]
doc=dict((i.filename,b) for i,b in members)['word/document.xml'].decode();pos=doc.rfind('<w:sectPr');pos=pos if pos>=0 else doc.rfind('</w:body>');assert pos>=0
entry='R999 '+at+'。'+note
doc=doc[:pos]+'<w:p><w:r><w:t xml:space="preserve">'+escape(entry)+'</w:t></w:r></w:p>'+doc[pos:];ET.fromstring(doc)
tmp=out/'updated.docx'
with zipfile.ZipFile(tmp,'x') as z:
 for i,b in members:z.writestr(i,doc.encode() if i.filename=='word/document.xml' else b)
with zipfile.ZipFile(tmp) as z:assert z.testzip() is None
assert word.read_bytes()==wb;os.replace(tmp,word)
tmp=out/'updated_index.md';tmp.write_bytes(ib+('\n\n'+entry+'\n').encode());assert index.read_bytes()==ib;os.replace(tmp,index)
with (C/'checkpoint/CURRENT_PROGRESS.md').open('a') as f:f.write('\n\nR999：用户明确暂停。控制变量方法要求与未证实连接假设已保存；等待明确恢复。\n')
(out/'helper.py').write_bytes(Path(__file__).read_bytes());storage.validate(out,expected=binding)
print(json.dumps(dict(pause_complete=not remaining and not errors,remaining=remaining,errors=errors,new_world_physical_steps=0,display_active=unit_info('simulation-resident-display-r993.service').get('ActiveState')),ensure_ascii=False))
