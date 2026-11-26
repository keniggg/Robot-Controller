"""Collect the specified frozen upstream identities; copy only the requested task text."""
import hashlib,json
from pathlib import Path
r=Path(__file__).resolve().parents[1];b=r.parent
attachment=Path('/home/zhuyupei/.codex/attachments/d988156b-3de8-4f02-9656-2b5705c96dc4/已粘贴的文本.txt')
target=r/'thesis_summary/任务原文.txt'
if target.exists():assert target.read_bytes()==attachment.read_bytes()
else:target.write_bytes(attachment.read_bytes())
selection={'ROBUST-04A':'results/decision.json','ROBUST-04':'results/decision.json','ROBUST-03A':'results/decision.json','ROBUST-03':'results/decision.json',
'ROBUST-02':'results/decision.json','OBSPOSE-03-TRACK-DIAG-01':'results/decision.json','OBSPOSE-03':'results/physical_exposure_readback.json',
'M3-ONLINE-01':'results/acceptance.json','M3-INDEP-01':'results/acceptance.json','M3-REAPPEAR-01':'results/acceptance.json',
'CONTACT-COOBS-01':'results/contact_full_archive_readback.json','CONTROL-HANDOFF-01':'results/acceptance.json'}
result=[]
for study,rel in selection.items():
    d=next(b.glob('SIM-VT-'+study+'_*'));m=d/'SHA256SUMS'
    lines=dict((s[66:],s[:64]) for s in m.read_text(encoding='utf-8-sig').splitlines() if len(s)>65)
    p=d/rel;h=hashlib.sha256(p.read_bytes()).hexdigest();assert lines[rel]==h,(p,h)
    obj=json.loads(p.read_text(encoding='utf-8-sig'))
    val={k:v for k,v in obj.items() if isinstance(v,(str,bool,int,float))} if isinstance(obj,dict) else {}
    result.append(dict(version=d.name,file=rel,sha256=h,manifest_sha256=hashlib.sha256(m.read_bytes()).hexdigest(),readback=val))
(r/'thesis_summary/requested_parent_readback.json').write_text(json.dumps(result,ensure_ascii=False,indent=2),encoding='utf-8')
print(len(result),'primary archives')
