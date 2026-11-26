import io,json,os,sys,time,zipfile,hashlib
from html import escape
from pathlib import Path
import xml.etree.ElementTree as ET
W=Path.cwd();sys.path.insert(0,str(W))
from simulation_validation.evidence import reference,write_new
from simulation_validation.isolation import _storage
C=Path('/home/zhuyupei/ssd_data/实验记录/Robot-Controller/maintenance/simulation_supplement_completion_20261109T041430Z');o=C/'pause_r1053';guard=o/'save_storage_check';s,b=_storage(guard,'ssd');guard.mkdir()
assert json.loads((C/'checkpoint/PAUSED.json').read_bytes())['user_paused']
notes='''R1053：用户明确“先暂停”，已锁定暂停，不自动恢复。所属R1035物理、CUDA、R3渲染数据和负载记录单元均已停止；R1050新任务和R1049新渲染从未启动；保留R1017常驻查看器，不连接硬件、不抬升。

最后已核对的实际任务为R1035：151855个实际mj_step、303.71000000072206秒仿真，三次补视动作、新视角RGB-D、配准和同计划重规划有证据。动态预测通过不代表世界闭合。实际预抓取动作到位并满足停止速度，随后原预抓取阶段被REFERENCE_RELEASE_NOT_SAME_WIRE拒绝（CONTACT_PREGRASP_REJECTED），未下降、未闭合。后续传感退出15秒超时造成缺封口结果；原失败和缺失文件保持原样。R1039b独立派生审计已通过，旧R1039审核器假阴性另留，R1045已同步Word与问题索引。

暂停时未验收工作：SDK同词心跳/订阅交接屏障候选已显式默认关闭接线；12项worker封口Mock对照已写；sensor_finalization与逐fsync进度候选已写但未完成最终静态复核/未运行回归。外层run的60秒统一封口监督和worker finalize_components尾部接线尚未应用，root_finalization_wiring.txt尚未生成。存在已知测试regex待修：原断言binding differs需兼容新invalid post-step sealing contract；需要恢复后复核干净close必须实际completed，completed后仅受60秒绝对上限。不能用当前未完成源码直接运行任务。

R1038和R1041分别已先冻结局部交接与落盘对照；R1040只读再次fsync已完成，22786次、2.390882394秒、文件字节与身份一致，但历史已部分刷新，不是新写冷盘上界。R1044八组受控回归脚本、R1046单次任务计划脚本、R1047启动器及R1051负载记录脚本只是准备文件，均未执行。无新实际任务、无新CUDA/R3会话，无后续自动重试。本轮未清理任何历史资料。

恢复后先复核未完成封口接线和候选负例，按冻结范围完成必要回归及来源绑定，全部通过才另行冻结单次固定场景至双侧受力闭合；保持原速度/物理/每步检查、360秒仿真资源时域、总wall1700秒和不抬升边界，实时性能另验。'''
(o/'PROGRESS.md').write_text(notes+'\n')
prior=json.loads((C/'source_manifest_r1029.json').read_bytes());members={}
base=W/'simulation_validation'
for p in base.rglob('*'):
 if p.is_file() and not p.is_symlink() and '_vendor' not in p.relative_to(base).parts and '__pycache__' not in p.parts and p.suffix in ('.py','.cpp','.hpp','.h','.html','.json','.md'):
  members[str(p.relative_to(W))]=p.read_bytes()
for p in (W/'.runtime/simulation_resume_r1017').glob('*.py'):
 members[str(p.relative_to(W))]=p.read_bytes()
archive=o/'unvalidated_source_and_helpers.zip'
with zipfile.ZipFile(archive,'x',compression=zipfile.ZIP_DEFLATED) as z:
 for n,raw in sorted(members.items()):z.writestr(n,raw)
with zipfile.ZipFile(archive) as z:
 assert z.testzip() is None
 assert set(z.namelist())==set(members)
 assert all(z.read(n)==raw for n,raw in members.items())
changed={str(W/n):dict(previous_sha256=prior['canonical_source_sha256'].get(str(W/n)),sha256=hashlib.sha256(raw).hexdigest()) for n,raw in members.items() if n.startswith('simulation_validation/') and Path(n).suffix in ('.py','.cpp','.hpp','.h','.html','.json') and prior['canonical_source_sha256'].get(str(W/n))!=hashlib.sha256(raw).hexdigest()}
refs={k:reference(C/p) for k,p in [('historical_review','runtime_review_r1035/results.json'),('partial_audit','task_evidence_r1039b/results.json'),('barrier_plan','reference_barrier_plan_r1038/criteria.json'),('sealing_plan','finalization_plan_r1041/criteria.json'),('flush_probe','finalize_probe_r1040/results.json'),('prior_checkpoint','checkpoint/PROGRESS_R1045.json')]}
write_new(o/'snapshot.json',dict(kind='unvalidated_paused_source_snapshot',archive=reference(archive),readback_verified=True,files={n:hashlib.sha256(raw).hexdigest() for n,raw in members.items()},source_changes_from_last_runtime=changed,last_runtime_manifest=reference(C/'source_manifest_r1029.json'),source_validated=False,tests_executed=False,physics_started=False,records=refs))
root=C.parents[1];word=root/'文档/实验运行日志.docx';index=root/'文档/问题回溯索引.md';wb=word.read_bytes();ib=index.read_bytes();(o/'before.docx').write_bytes(wb);(o/'before_index.md').write_bytes(ib)
with zipfile.ZipFile(io.BytesIO(wb)) as z:items=[(i,z.read(i.filename)) for i in z.infolist()]
doc=dict((i.filename,d) for i,d in items)['word/document.xml'].decode();pos=doc.rfind('<w:sectPr');pos=pos if pos>=0 else doc.rfind('</w:body>');assert pos>=0;doc=doc[:pos]+'<w:p><w:r><w:t xml:space="preserve">'+escape(notes)+'</w:t></w:r></w:p>'+doc[pos:];ET.fromstring(doc);tmp=o/'updated.docx'
with zipfile.ZipFile(tmp,'x') as z:
 for i,d in items:z.writestr(i,doc.encode() if i.filename=='word/document.xml' else d)
with zipfile.ZipFile(tmp) as z:assert z.testzip() is None
assert word.read_bytes()==wb;os.replace(tmp,word);tmp=o/'updated_index.md';tmp.write_bytes(ib+('\n\n'+notes+'\n').encode());assert index.read_bytes()==ib;os.replace(tmp,index)
with (C/'checkpoint/CURRENT_PROGRESS.md').open('a') as f:f.write('\n\n'+notes+'\n')
write_new(C/'checkpoint/PROGRESS_R1053.json',dict(at_utc_ns=time.time_ns(),user_paused=True,automatic_resume=False,status='explicitly paused; original pregrasp release rejection remains; unvalidated local candidates saved',progress=reference(o/'PROGRESS.md'),snapshot=reference(o/'snapshot.json'),units=reference(o/'units.json'),simulation_phase_success=False,lift_tested=False,source_validated=False,storage_binding=b))
(o/'save_helper.py').write_bytes(Path(__file__).read_bytes());s.validate(o,expected=b)
assert json.loads((C/'checkpoint/PAUSED.json').read_bytes())['user_paused']
print('R1053 progress, unvalidated source bytes, Word/index saved; paused')
