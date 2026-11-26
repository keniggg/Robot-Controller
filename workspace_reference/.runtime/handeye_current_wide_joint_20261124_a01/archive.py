"""Seal completed calibration evidence and append a verified Word log entry. No robot calls."""
from pathlib import Path
from datetime import datetime,timezone,timedelta
import json,hashlib,shutil,subprocess,os,zipfile,html,xml.etree.ElementTree as ET
R=Path('/home/zhuyupei/alicia_wa_full');P=Path(__file__).resolve().parent;M=Path('/home/zhuyupei/ssd_data/实验记录/Robot-Controller/maintenance');read=lambda p:json.loads(Path(p).read_text());sha=lambda p:hashlib.sha256(Path(p).read_bytes()).hexdigest()
assert subprocess.check_output(['findmnt','-n','-T',str(M),'-o','UUID,FSTYPE'],text=True).split()==['32eb02e3-31f1-42c4-9b1a-6af81f5751e3','ext4']
end=read(M/'handeye_return_repeat_20261124T051516896685Z/END.json');assert end['target_reached'] and end['completed_steps']==29
d=read(P/'evaluation_final.json');repeat=read(P/'repeat_check.json');c=read(P/'candidate_frozen.json');scope=read(P/'USER_ACCEPTANCE_SCOPE.json');assert d['summary']['prospective_return']['paired_effective78']['center_mm']['n']==29 and not d['failed'] and not d['pending']
out=M/('handeye_current_assembly_recalibration_'+datetime.now(timezone.utc).strftime('%Y%m%dT%H%M%S%fZ'));out.mkdir()
def save(p,x):
 with Path(p).open('x') as f:json.dump(x,f,indent=2,ensure_ascii=False,allow_nan=False)
indices={}
for name in ['handeye_effective_model8_20261124_a01','handeye_effective_model8_external_20261124_a01','handeye_return_repeat_20261124_a01','handeye_current_wide_rigid_20261124_a01','handeye_current_wide_joint_20261124_a01']:
 src=R/'.runtime'/name
 for f in src.rglob('*'):
  if not f.is_file() or '__pycache__' in f.parts or f.suffix=='.pyc':continue
  dest=out/'sources'/name/f.relative_to(src);dest.parent.mkdir(parents=True,exist_ok=True);shutil.copy2(f,dest);assert sha(f)==sha(dest);indices[str(f)]={'copy':str(dest.relative_to(out)),'sha256':sha(f),'bytes':f.stat().st_size}
span=read(P/'current_observation_span.json');stat=d['summary']['prospective_return'];pair=d['pairwise_current_board'];date=datetime.now(timezone(timedelta(hours=-8))).isoformat()
text=f'''# 当前装配大跨度手眼/运动学排查记录

记录时间（美国洛杉矶 UTC-08:00）：{date}

用户最新要求：旧成功记录保留作历史参考，不再作为当前装配标定的否决项。机械臂结构变化仍属假设，未证实。

真实取景覆盖：同一固定板87个训练/保留姿态，图像推算相机平移最大{span['maximum_translation_mm']:.3f} mm，旋转最大{span['maximum_rotation_deg']:.3f}°。随后新采集29个回程姿态；29/29 原保护运动完成，回到相同SDK控制器参考。它们均未参与两版新参数拟合，但包含对既往姿态的回程复测，不冒充29个全新独立姿态。

当前新参数训练78站，保留检查9站，新回程29站。纯手眼与配套运动学候选使用相同训练输入和固定求解方式；无追加拟合或按回程重调参数。

|新回程29站，板中心相对训练均值|中位数 mm|p95 mm|最大 mm|
|---|---:|---:|---:|
'''
for n in ['deployed','new_rigid78','paired_effective78']:
 s=stat[n]['center_mm'];text+=f"|{n}|{s['p50']:.3f}|{s['p95']:.3f}|{s['max']:.3f}|\n"
text+='\n全体当前板观测的成对最大板中心距离：'+json.dumps({n:v['max_center_distance_mm'] for n,v in pair.items()},ensure_ascii=False)+' mm。该值不是夹爪TCP定位实测。\n'
text+='\n同SDK参考回程，经各版实测关节FK补偿后的板中心差：'+json.dumps({n:v['board_centre_repeat_mm'] for n,v in repeat['scores'].items()},ensure_ascii=False)+' mm。原始关节差：'+json.dumps(repeat['raw_q_delta_deg'])+' deg。控制器目标相同，但实测关节最大相差约0.703°，图像推算相机位置变化3.809 mm。因此0.583 mm是经实际关节姿态补偿后的板一致性，不是机械臂端点重复定位精度；单次回程不能证明全空间无回差或无柔性变形。\n'
text+='\n候选：手眼矩阵与Joint2/3相反等效修正、Joint5等效修正配套，角度 deg='+json.dumps(c['effective_offsets_deg'])+'。这些是模型拟合参数，不是已测实机零位；不写固件或SDK零位。\n'
text+='\n现状：正式手眼、URDF、控制参数未变；未部署、未发起抓取或抬升。独立模型及手眼已编码为review_only_pair，187项离线FK等价核对最大矩阵差1.23e-15以内；原加载器纯函数离线读回一致；原运行诊断守卫仍拒绝未经资格绑定的新模型，没有绕过。配套模型如需上线，须先单独批准/核对其模型绑定和实际加载，不能仅替换手眼文件。\n'
text+='\n原始运动目录：'+str(M/'handeye_return_repeat_20261124T051516896685Z')+'\n\n先前大跨度最后一步仍保留failed：board source is stale, future or before frozen epoch；该步发送过1条命令，不改写为成功。回程是另一次独立实测。\n'
text+='\n主要证据：sources/handeye_current_wide_joint_20261124_a01/evaluation_final.json、repeat_check.json、USER_ACCEPTANCE_SCOPE.json、candidate_frozen.json、review_only_pair/artifact_check.json、review_only_pair/loader_check.json；全部源文件/副本哈希见COPY_INDEX.json。旧成功与近期故障回放的原值均保留，未删除。\n'
(out/'REPORT.md').write_text(text)
save(out/'COPY_INDEX.json',indices)
doc=M.parent/'文档/实验运行日志.docx';oldsha=sha(doc);oldmode=doc.stat().st_mode&0o777;backup=out/'实验运行日志.before.docx';shutil.copy2(doc,backup);assert sha(backup)==oldsha
assert not (doc.parent/('~$'+doc.name)).exists(),'Word lock exists; summary sealed but document update stopped'
with zipfile.ZipFile(doc) as z:
 assert z.testzip() is None;entries=[(i,z.read(i.filename)) for i in z.infolist()];comment=z.comment
content=next(data for i,data in entries if i.filename=='word/document.xml');xml=content.decode('utf-8');ET.fromstring(xml);assert 'xmlns:w="http://schemas.openxmlformats.org/wordprocessingml/2006/main"' in xml
paragraphs=['当前装配重新标定与大跨度复测 '+date,'用户确认：旧成功记录保留历史参考，不再作为当前装配新参数的否决条件；结构变化未证实。',f"当前取景跨度 {span['maximum_translation_mm']:.3f} mm / {span['maximum_rotation_deg']:.3f}°；新回程29/29完成并回到相同SDK参考。",'新回程板中心最大偏差：原参数 %.3f mm，纯手眼 %.3f mm，手眼+配套运动学 %.3f mm。'%(stat['deployed']['center_mm']['max'],stat['new_rigid78']['center_mm']['max'],stat['paired_effective78']['center_mm']['max']),'同SDK目标回程经实际关节FK补偿后的板中心差（配套候选） %.3f mm；实测关节最大相差约0.703度，相机图像推算平移3.809 mm。前者不是机械臂端点重复定位精度。'%repeat['scores']['paired_effective78']['board_centre_repeat_mm'],'配套修正仅为模型候选；未写固件或SDK零位，未部署、未抓取，正式手眼与URDF保持当前值。新模型接纳/实际加载尚须审批核对。','完整记录：'+str(out/'REPORT.md')]
addition=''.join('<w:p><w:r><w:t xml:space="preserve">'+html.escape(t)+'</w:t></w:r></w:p>' for t in paragraphs);point=xml.rfind('<w:sectPr');point=point if point>=0 else xml.rfind('</w:body>');assert point>0
new=(xml[:point]+addition+xml[point:]).encode('utf-8');ET.fromstring(new);tmp=out/'实验运行日志.updated.docx'
with zipfile.ZipFile(tmp,'x') as z:
 z.comment=comment
 for info,data in entries:z.writestr(info,new if info.filename=='word/document.xml' else data)
with zipfile.ZipFile(tmp) as z:
 assert z.testzip() is None
 for info,data in entries:
  if info.filename!='word/document.xml':assert z.read(info.filename)==data
 for t in paragraphs:assert t in ''.join(ET.fromstring(z.read('word/document.xml')).itertext())
assert sha(doc)==oldsha,'Word log changed concurrently; no overwrite'
os.chmod(tmp,oldmode);newsha=sha(tmp);os.replace(tmp,doc);assert sha(doc)==newsha
save(out/'WORD_UPDATE.json',dict(path=str(doc),before_sha256=oldsha,after_sha256=newsha,backup=str(backup),paragraphs_added=len(paragraphs),other_zip_members_unchanged=True))
save(P/'SSD_ARCHIVE.json',dict(path=str(out),report_sha256=sha(out/'REPORT.md'),copy_count=len(indices),word_receipt=str(out/'WORD_UPDATE.json')))
print(str(out));print('REPORT',sha(out/'REPORT.md'),'Word update verified')
