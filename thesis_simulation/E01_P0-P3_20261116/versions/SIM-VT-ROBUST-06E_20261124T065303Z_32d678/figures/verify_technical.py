"""Readback of the published figures and numerical dependencies, including aliases."""
from pathlib import Path
from hashlib import sha256
import json, subprocess
from PIL import Image
F=Path(__file__).resolve().parent;R=F.parent
manifest=json.loads((F/'figure_manifest.json').read_text())
assert [x['figure']for x in manifest]==[f'F{i:02d}'for i in range(1,11)]
verified=[]
for row in manifest:
    stem=row['figure']
    for f,h in list(row['files'].items())+[(x['path'],x['sha256'])for x in row['source_bindings']]:
        p=R/f
        assert sha256(p.read_bytes()).hexdigest()==h,(f,h)
    png=F/'thesis_png'/(stem+'.png');pdf=F/'thesis_pdf'/(stem+'.pdf')
    with Image.open(png) as im:
        assert im.size[0]>=1400 and im.size[1]>=900
        size=list(im.size);im.verify()
    summary=subprocess.check_output(['pdfinfo',str(pdf)],text=True)
    assert any(x.split(':')[-1].strip()=='1' for x in summary.splitlines() if x.startswith('Pages:'))
    verified.append({'figure':stem,'png_pixel_dimensions':size,'pdf_pages':1,'checked_source_files':len(row['source_bindings']),'checked_generated_files':len(row['files'])})
print(json.dumps({'figures':verified,'count':len(verified),'integrity':'PASS'},ensure_ascii=False))
