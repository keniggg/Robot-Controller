import io,json,os,sys,time,zipfile
from html import escape
from pathlib import Path
import xml.etree.ElementTree as ET
W=Path.cwd();sys.path.insert(0,str(W))
from simulation_validation.evidence import reference,write_new
from simulation_validation.isolation import _storage
C=Path('/home/zhuyupei/ssd_data/实验记录/Robot-Controller/maintenance/simulation_supplement_completion_20261109T041430Z');o=C/'checkpoint_r1045';s,b=_storage(o,'ssd');o.mkdir()
notes='R1045：R1035实际任务已停止，常驻Windows显示数据服务继续保留。R1039b对原round、停止marker及逐步轨迹独立读回核对：151855个mj_step、303.71000000072206秒仿真时间，三次补视动作均到位并满足停止速度；新视角RGB-D、配准与同计划重规划已有原始证据。原动态预测通过至加载闭合，但仅为预测组件证据。实际世界第四个191.445015043秒预抓取动作到位并停止，随后原预抓取阶段在driver RELEASE_COMMIT被REFERENCE_RELEASE_NOT_SAME_WIRE拒绝，因此整个预抓取阶段仍为CONTACT_PREGRASP_REJECTED，未下降或闭合；不抬升、无硬件。\n\n第一阻断的源码线索为同值SDK心跳实际提交与2ms延迟订阅缓存之间的交接窗口：实际written_stamp刚更新，缓存sdk_stamp仍为前一笔，原pending_complete要求精确一致，进而stable=false。数值相同不能代替交接完整性；真实驱动也保留同值心跳，不能把新候选写成原有门控语义。R1038先冻结仅用于隔离仿真的SDK写入屏障候选：配对PREPARED/RELEASE_PENDING阶段保持相同实际ctrl并排空已有真实订阅，暂停可选同词提交，原release、时效和租约检查均保留；等待局部反例和负例通过，尚不宣称修正通过。\n\n原任务随后在传感退出等待15秒时被杀，4556帧均完整交付消费，缺sensor子结果、world worker结果和图封口结果均如实保留。R1040对已停止且已部分刷新历史spool只读描述符再次执行原flush：22786次fsync、2.390882394秒，前后全部字节和inode/mtime身份相同。此结果不是新写冷盘时延上界，也未证明原超时发生的具体syscall。R1041另冻结落盘封口进度契约：每成功fsync才计数，15秒无完成工作或60秒绝对上限均失败，总wall1700秒不加长，process-rgbd物理窗口因60秒封口预留缩短50秒。组件验证仍待完成。\n\nR1039初版审计将传输请求JSON与准备请求JSON的不同序列化哈希强行相等，造成派生审查假阴性；原件未变。已另存R1039b，分别核对原SHA并严格比较规范JSON内容、回报绑定与完整预测阶段，派生证据审核通过；旧审计完整保留。所有实际世界完整链路验收仍未通过。接下来完成局部回归，再按单次冻结场景验证屏障，不能改写R1035失败。'
(o/'PROGRESS.md').write_text(notes+'\n')
refs={k:reference(C/p) for k,p in [('resume','resume_r1017/authorization.json'),('historical_review','runtime_review_r1035/results.json'),('derived_partial_audit','task_evidence_r1039b/results.json'),('initial_audit_false_negative','task_evidence_r1039/results.json'),('flush_probe','finalize_probe_r1040/results.json'),('barrier_plan','reference_barrier_plan_r1038/criteria.json'),('sealing_plan','finalization_plan_r1041/criteria.json')]}
write_new(C/'checkpoint/PROGRESS_R1045.json',dict(at_utc_ns=time.time_ns(),user_paused=False,status='R1035 stopped after actual pregrasp action; release rejected, isolated local SDK-barrier and sealing contrasts pending',records=refs,progress=reference(o/'PROGRESS.md'),simulation_phase_success=False,lift_tested=False,storage_binding=b))
root=C.parents[1];word=root/'文档/实验运行日志.docx';index=root/'文档/问题回溯索引.md';wb=word.read_bytes();ib=index.read_bytes();(o/'before.docx').write_bytes(wb);(o/'before_index.md').write_bytes(ib)
with zipfile.ZipFile(io.BytesIO(wb)) as z:members=[(i,z.read(i.filename)) for i in z.infolist()]
doc=dict((i.filename,d) for i,d in members)['word/document.xml'].decode();pos=doc.rfind('<w:sectPr');pos=pos if pos>=0 else doc.rfind('</w:body>');assert pos>=0;doc=doc[:pos]+'<w:p><w:r><w:t xml:space="preserve">'+escape(notes)+'</w:t></w:r></w:p>'+doc[pos:];ET.fromstring(doc);tmp=o/'updated.docx'
with zipfile.ZipFile(tmp,'x') as z:
 for i,d in members:z.writestr(i,doc.encode() if i.filename=='word/document.xml' else d)
with zipfile.ZipFile(tmp) as z:assert z.testzip() is None
assert word.read_bytes()==wb;os.replace(tmp,word);tmp=o/'updated_index.md';tmp.write_bytes(ib+('\n\n'+notes+'\n').encode());assert index.read_bytes()==ib;os.replace(tmp,index)
with (C/'checkpoint/CURRENT_PROGRESS.md').open('a') as f:f.write('\n\n'+notes+'\n')
(o/'helper.py').write_bytes(Path(__file__).read_bytes());s.validate(o,expected=b);print('R1045 partial actual-world evidence and distinct first/secondary failures saved')
