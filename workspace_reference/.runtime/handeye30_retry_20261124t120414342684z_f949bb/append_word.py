from datetime import datetime,timedelta,timezone
import hashlib
import html
import json
import os
from pathlib import Path
import sys
import xml.etree.ElementTree as ET
import zipfile

stage=Path(__file__).resolve().parent
plan=json.loads((stage/'plan.json').read_bytes())
work=Path('/home/zhuyupei/alicia_wa_full/.worktrees/protocol-v3-upgrade')
sys.path.insert(0,str(work/'tools'))
from experiment_storage import select

storage=select('ssd',config_path=work/'.runtime/experiment_storage.json')
audit=storage.maintenance_root/plan['run_id']
identity=storage.validate(audit)
assert identity['filesystem_uuid']=='32eb02e3-31f1-42c4-9b1a-6af81f5751e3'
prior=Path(plan['deployment_dir'])
terminal=json.loads((prior/'attempt_terminal.json').read_bytes())
record=Path(terminal['record'])
assert terminal['manual_restored'] and not terminal['grasp_service_called']
assert 'exact_rgbd_stream_stale' in terminal['terminal']
doc=storage.base/'文档'/'实验运行日志.docx'
assert doc.resolve()==doc and not (doc.parent/('~$'+doc.name)).exists()
audit.mkdir(exist_ok=False)
original=doc.read_bytes()
sha=lambda b:hashlib.sha256(b).hexdigest()
original_sha=sha(original)
backup=audit/'实验运行日志.before_retry.docx'
backup.write_bytes(original)
assert sha(backup.read_bytes())==original_sha
root_time=datetime.now(timezone(timedelta(hours=-8))).isoformat(timespec='seconds')
paragraphs=[
    '30 组手眼在位抓取记录 '+root_time+'（PST）',
    '记录号 '+record.name+'。30 组数据求出的手眼参数已由实时静态 TF 读回复核。运动学模型、驱动和原机械臂控制周期保持不变。',
    '初始视角缺少双侧接触面证据，选择补充视角。一次审计记录的 75 个候选中，73 个没有暴露所需侧面，2 个观测基线不足，未形成可执行预览。空计划 ID 拒绝是未生成计划的后续表现。',
    '终止原因为 TARGET_LOST: exact_rgbd_stream_stale。尚未核实同步 RGB-D 过期的来源。未调用抓取服务、未下发补视、夹持或抬升，已确认切回手动。本次没有验证新手眼在补视到位后的在线复测。',
    '部署与终止回执 '+str(prior/'attempt_terminal.json')+'。任务日志 '+str(record/'runner.log')+'。'
]
with zipfile.ZipFile(backup) as z:
    assert z.testzip() is None
    entries=[(info,z.read(info.filename)) for info in z.infolist()]
    comment=z.comment
xml=next(data for info,data in entries if info.filename=='word/document.xml').decode('utf-8')
old_xml=ET.fromstring(xml)
body=old_xml.find('{http://schemas.openxmlformats.org/wordprocessingml/2006/main}body')
assert body is not None
assert str(prior/'attempt_terminal.json') not in xml
extra=''.join('<w:p><w:r><w:t xml:space="preserve">'+html.escape(p)+'</w:t></w:r></w:p>' for p in paragraphs)
pos=xml.rfind('<w:sectPr')
if pos<0:
    pos=xml.rfind('</w:body>')
assert pos>0
new=(xml[:pos]+extra+xml[pos:]).encode()
ET.fromstring(new)
tmp=audit/'实验运行日志.after_retry.docx'
with zipfile.ZipFile(tmp,'x') as z:
    z.comment=comment
    for info,data in entries:
        z.writestr(info,new if info.filename=='word/document.xml' else data)
with zipfile.ZipFile(tmp) as z:
    assert z.testzip() is None
    for info,data in entries:
        if info.filename!='word/document.xml':
            assert z.read(info.filename)==data
    values=''.join(ET.fromstring(z.read('word/document.xml')).itertext())
    assert all(p in values for p in paragraphs)
assert sha(doc.read_bytes())==original_sha
assert not (doc.parent/('~$'+doc.name)).exists()
os.chmod(tmp,doc.stat().st_mode&0o777)
newhash=sha(tmp.read_bytes())
os.replace(tmp,doc)
assert sha(doc.read_bytes())==newhash
(audit/'WORD_UPDATE.json').write_text(json.dumps(dict(doc=str(doc),backup=str(backup),before_sha256=original_sha,
    after_sha256=newhash,added_paragraphs=len(paragraphs),other_zip_members_unchanged=True,
    associated_previous_run=str(record)),indent=2,ensure_ascii=False)+'\n')
(audit/'authorization.json').write_text(json.dumps(dict(source='actual_user_message',text=plan['text'],
    authorized_attempts=1,mode='unknown',strategy='observe_return',storage=identity,
    measured_actuation_confirmation_required=True),indent=2,ensure_ascii=False)+'\n')
print(audit,flush=True)
