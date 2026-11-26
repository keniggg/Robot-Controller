import io,json,os,sys,time,zipfile
from html import escape
from pathlib import Path
import xml.etree.ElementTree as ET
W=Path.cwd();sys.path.insert(0,str(W))
from simulation_validation.evidence import reference,write_new
from simulation_validation.isolation import _storage
C=Path('/home/zhuyupei/ssd_data/实验记录/Robot-Controller/maintenance/simulation_supplement_completion_20261109T041430Z');o=C/'checkpoint_r1063';s,b=_storage(o,'ssd');o.mkdir()
notes='R1063：R1050固定场景任务已结束，精确所属CUDA/R3数据会话已由R1052审核后关闭，常驻查看器保留。实际148658个mj_step、297.31600000069153秒仿真；三次补视动作、到位后新RGB-D、重规划、原动态预测及实际预抓取动作均有完成证据。R1052完整链路仍未通过：未实际下降或闭合，抬升不测试。\n\n上一阻断REFERENCE_RELEASE_NOT_SAME_WIRE本次通过。独立paired SDK写屏障在PREPARED和RELEASE_PENDING均实际进出，累计抑制14/30笔可选同词SDK提交；逐步真实8路ctrl全部保持不变，原release门控未改；R1052对应check通过。传感封口修正也实际通过：17845文件、4461目录、1654730061字节逐fsync完成，实际15.734885984秒flush（旧固定15秒等待本次不足）；最后fsync距物理停止18.933秒、world汇总约24.73秒，均在独立60秒资源限内。child/parent/graph完整退出无后台错误，worker finalization_complete=true，firstfailure未被cleanup覆盖。\n\n新首拒绝发生在未执行的下降/抓取位姿轨迹规划：CONTACT_LINEAR_COMPENSATION_FAILED，goal_index2，nominal_continuous_geometry，reason=controller desired state is not a stationary hold。原native retime查询sequence8739保留12点，重建2133字节SHA严格等于失败trajectory_sha9783e174d05e13b74edd85d78c086737642e6760b6864aafe8a2e5fdb9a279c6。其首点速度全0、Joint1规划加速度2.4598346375151123e-05；caller却将此规划首点传作真实controller_desired。反观失败前1秒50帧真实controller desired位置恒定、v/a精确0，所选帧仅24ms旧；SDK/accepted新鲜且恒定。原provider内部completed_reference快照未单独保留，记录重放不冒充已调用live provider资格。\n\nR1060已先冻结局部对照：不改轨迹字节、导数、速度/几何门限，仅将基线参数改用原_observation_reference_for_domain提供的真实静止状态，nominal按原source-bias model映至physical、shifted保留wire。运动/陈旧/所有权/model不匹配仍由原provider与validator拒绝。R1061已无损导出controller消息及原richplan、绑定和窗口；局部重放脚本R1062准备中，新增候选实现/接线仍未验收，不启动下一物理任务。真实生产源码保持只读，39份预测资格来源不变。\n\n资源只读分析：旧R1035的1214.684秒物理阶段中mj_step仅21.222秒；controller与graph.update合695.744秒（含同步等待），实际一次CUDA端到端0.439秒，不能将整个慢速归为Windows网络或GPU，也未据此更改当前实时验收。'
(o/'PROGRESS.md').write_text(notes+'\n')
refs={k:reference(C/p) for k,p in [('resume','resume_r1054/authorization.json'),('prior_checks','handoff_finalize_checks_r1057/results.json'),('source_used','source_manifest_r1057.json'),('actual_review','runtime_review_r1052/results.json'),('world_result','link_r1048/experiments/gpu_render_task_r1050/physics/worker_results.json'),('new_local_plan','contact_baseline_plan_r1060/criteria.json'),('controller_input','contact_baseline_inputs_r1061/controller_binding.json')]}
write_new(C/'checkpoint/PROGRESS_R1063.json',dict(at_utc_ns=time.time_ns(),user_paused=False,status='R1050 source release and durable sealing verified; next first failure contact planned-point baseline role under local replay',records=refs,progress=reference(o/'PROGRESS.md'),simulation_phase_success=False,lift_tested=False,storage_binding=b))
root=C.parents[1];word=root/'文档/实验运行日志.docx';index=root/'文档/问题回溯索引.md';wb=word.read_bytes();ib=index.read_bytes();(o/'before.docx').write_bytes(wb);(o/'before_index.md').write_bytes(ib)
with zipfile.ZipFile(io.BytesIO(wb)) as z:members=[(i,z.read(i.filename)) for i in z.infolist()]
doc=dict((i.filename,d) for i,d in members)['word/document.xml'].decode();pos=doc.rfind('<w:sectPr');pos=pos if pos>=0 else doc.rfind('</w:body>');assert pos>=0;doc=doc[:pos]+'<w:p><w:r><w:t xml:space="preserve">'+escape(notes)+'</w:t></w:r></w:p>'+doc[pos:];ET.fromstring(doc);tmp=o/'updated.docx'
with zipfile.ZipFile(tmp,'x') as z:
 for i,d in members:z.writestr(i,doc.encode() if i.filename=='word/document.xml' else d)
with zipfile.ZipFile(tmp) as z:assert z.testzip() is None
assert word.read_bytes()==wb;os.replace(tmp,word);tmp=o/'updated_index.md';tmp.write_bytes(ib+('\n\n'+notes+'\n').encode());assert index.read_bytes()==ib;os.replace(tmp,index)
with (C/'checkpoint/CURRENT_PROGRESS.md').open('a') as f:f.write('\n\n'+notes+'\n')
(o/'helper.py').write_bytes(Path(__file__).read_bytes());s.validate(o,expected=b);print('R1063 actual handoff/sealing pass and distinct linear baseline failure saved')
