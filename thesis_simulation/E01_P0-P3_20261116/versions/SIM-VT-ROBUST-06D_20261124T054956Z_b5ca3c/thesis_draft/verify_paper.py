"""Check manuscript links, image data/provenance, phase-2 fixtures and all source hashes."""
from pathlib import Path
import json,hashlib,re,subprocess,sys,collections,csv
from PIL import Image
R=Path(__file__).resolve().parents[1]
def h(p):
    sha=hashlib.sha256()
    with p.open('rb') as f:
        for data in iter(lambda:f.read(1048576),b''):sha.update(data)
    return sha.hexdigest()
def read(f):return json.loads(f.read_bytes())
sources=read(R/'thesis_draft/evidence_sources.json')
for p,val in sources.items():assert h(R.parent/p)==val,p
figs=read(R/'thesis_figures/figure_manifest.json')
assert [f['id'] for f in figs]==[f'F{i:02d}' for i in range(1,11)]
for f in figs:
    for p,expected in f['files'].items(): assert h(R/'thesis_figures'/p)==expected,p
    per=read(R/'thesis_figures/numerical_sources'/(f['id']+'.json'))
    assert per['sources'] and all(sources[p]==v for p,v in per['sources'].items())
    with Image.open(R/'thesis_figures/png'/(f['id']+'.png')) as im:
        assert im.width>=1000 and im.height>=500
        im.verify()
    assert (R/'thesis_figures/pdf'/(f['id']+'.pdf')).read_bytes().startswith(b'%PDF-')
links=0
for p in [*sorted((R/'thesis_draft').glob('*.md')),*sorted((R/'phase2_preparation').glob('*.md'))]:
    for dest in re.findall(r'\]\(([^)]+)\)',p.read_text()):
        if dest.startswith(('http://','https://')):continue
        assert (p.parent/dest).exists(),(p,dest)
        links+=1
txt=(R/'thesis_draft/第一阶段论文初稿.md').read_text()
assert len(re.findall(r'^## [0-9]+　',txt,flags=re.M))==12
test=subprocess.check_output([sys.executable,'-B',str(R/'phase2_preparation/check_dataset.py'),'--self-test'],text=True).strip()
a=read(R/'thesis_figures/numerical_sources/F10.json')['values']
assert len({r['source'] for r in a.values()})==3 and len(a)==4
assert [r['usable'] for r in a.values()]==[0,13,13,0]
b=read(R/'thesis_figures/numerical_sources/F08.json')['values']
assert len(b['new_steps'])==247 and max(b['new_steps'])==32 and b['new_steps'].count(0)==176
assert max(b['steps'])==142 and b['steps'].count(0)==39
out={'status':'PASS','figures':len(figs),'png':10,'pdf':10,'numerical_figure_records':10,'primary_files':len(sources),'sealed_predecessor_files':sum(not p.startswith(R.name+'/') for p in sources),'current_version_files':sum(p.startswith(R.name+'/') for p in sources),'local_links_verified':links,'article_sections':12,'schema_fixtures':test,'phase2_status':'HOLD','new_training_or_physical_trials':0}
if '--receipt' in sys.argv:
    (R/'thesis_draft/复核回执.json').write_text(json.dumps(out,ensure_ascii=False,indent=2))
print(json.dumps(out,ensure_ascii=False))
