import io,json,os,sys,time,zipfile
from html import escape
from pathlib import Path
import xml.etree.ElementTree as ET
W=Path.cwd();sys.path.insert(0,str(W))
from simulation_validation.evidence import reference,write_new
from simulation_validation.isolation import _storage
C=Path('/home/zhuyupei/ssd_data/实验记录/Robot-Controller/maintenance/simulation_supplement_completion_20261109T041430Z');o=C/'checkpoint_r1037';s,b=_storage(o,'ssd');o.mkdir()
notes='''R1037：用户明确恢复并允许子代理，按控制变量方法继续。夹具缺curve_start已按真实构造默认值补齐，R1018原失败组10项重跑通过，复用17项未改通过结果。独立审查构造了多轴反例：旧R1012候选错误借另一轴旧位移保持确认；R1019在原头文件/旧候选上已实测对照。R1020将已确认状态下的新探测、初始轴和活动新增轴资格统一，原初次确认、活动截止、时效和阈值不变。R1021三条多轴序列、同实际记录重放、9负例和19接线检查全部通过；生产文件保持只读。

候选实际任务R1025在首帧RGB-D阶段中断，0物理步，原worker/graph结果缺失已如实记录。Windows回执为RemoteDisconnected、0帧、38.125秒。父管道等待与子渲染截止分别保留，不能将它记成候选动作失败。独立R1028检查首次场景下载后客户端本地初始化与服务端5秒空闲连接的交接，/scene响应显式结束连接，Windows四文件无修改。R1029共61项检查通过。R1030使用R1025同一历史状态完成真实RTX4070首帧，2.249秒往返、约0.099秒GPU渲染，原模型/资产/状态/时戳完整、0物理步；该组件通过不能代表完整任务，历史断线具体请求位置仍无本地请求级堆栈。

随后按R1031冻结一次固定场景实际任务R1035，CUDA/link_r1033和R3/render_task_r1034均实际注册，历史GPU往返通过，启动器约18秒。实际首帧已返回，图进程初始化84.285秒，物理状态正在推进。候选仍未完成实际世界闭合验收；不抬升、不接硬件，实时性能另验。

同一SSD当前约101GiB可用，超过原7GiB启动门槛。本轮未执行R1015去重计划或任何删除；空间增加原因在本任务证据中未知。子代理存储检查确认挂载身份及必要输入有效。当前活动来源source_manifest_r1029.json。'''
(o/'PROGRESS.md').write_text(notes+'\n')
refs={k:reference(C/p) for k,p in [('resume','resume_r1017/authorization.json'),('fixture','fixture_checks_r1018/results.json'),('counterexample','multiaxis_counterexample_r1019/results.json'),('candidate_checks','candidate_axis_checks_r1021/results.json'),('startup_failure','startup_interruption_review_r1025/results.json'),('connection_checks','scene_connection_checks_r1029/results.json'),('history_frame','render_cold_r1030/results.json'),('runtime_plan','runtime_plan_r1031/criteria.json'),('task_start','gpu_render_task_r1032/start.json'),('actual_workers','gpu_render_task_r1032/actual_worker.json'),('source_manifest','source_manifest_r1029.json')]}
write_new(C/'checkpoint/PROGRESS_R1037.json',dict(at_utc_ns=time.time_ns(),user_paused=False,status='fixed-scene candidate world task R1035 running after isolated transport repair',records=refs,progress=reference(o/'PROGRESS.md'),simulation_phase_success=False,lift_tested=False,storage_binding=b))
root=C.parents[1];word=root/'文档/实验运行日志.docx';index=root/'文档/问题回溯索引.md';wb=word.read_bytes();ib=index.read_bytes();(o/'before.docx').write_bytes(wb);(o/'before_index.md').write_bytes(ib)
with zipfile.ZipFile(io.BytesIO(wb)) as z:members=[(i,z.read(i.filename)) for i in z.infolist()]
doc=dict((i.filename,d) for i,d in members)['word/document.xml'].decode();pos=doc.rfind('<w:sectPr');pos=pos if pos>=0 else doc.rfind('</w:body>');assert pos>=0;doc=doc[:pos]+'<w:p><w:r><w:t xml:space="preserve">'+escape(notes)+'</w:t></w:r></w:p>'+doc[pos:];ET.fromstring(doc);tmp=o/'updated.docx'
with zipfile.ZipFile(tmp,'x') as z:
 for i,d in members:z.writestr(i,doc.encode() if i.filename=='word/document.xml' else d)
with zipfile.ZipFile(tmp) as z:assert z.testzip() is None
assert word.read_bytes()==wb;os.replace(tmp,word);tmp=o/'updated_index.md';tmp.write_bytes(ib+('\n\n'+notes+'\n').encode());assert index.read_bytes()==ib;os.replace(tmp,index)
with (C/'checkpoint/CURRENT_PROGRESS.md').open('a') as f:f.write('\n\n'+notes+'\n')
(o/'helper.py').write_bytes(Path(__file__).read_bytes());s.validate(o,expected=b);print('R1037 live task/source and all controlled-variable outcomes saved')
