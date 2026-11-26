"""Rebuild all six figures in an empty disposable directory, without starting a simulator."""
from pathlib import Path
import json,csv,subprocess,sys,tempfile,os,shutil,hashlib,re
R=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(R/'audit'))
from common import rows,digest
def pdf_body(p):
    # PDF CreationDate is process wall time and is allowed to differ.
    return re.sub(rb'(/CreationDate\s*\()D:\d{14}(?:Z|[+-]\d{2}\x27?\d{2}\x27?)?(\))',rb'\1normalized\2',p.read_bytes())
def check():
    records=rows(R/'figures/figure_manifest.csv')
    required={'audit/common.py','figures/plot.py'}
    for f in records:
        required.update(json.loads((R/f['numbers']).read_text(encoding='utf-8'))['inputs'])
    with tempfile.TemporaryDirectory(prefix='figure_rebuild_') as td:
        base=Path(td)
        for file in sorted(required):
            dst=base/file;dst.parent.mkdir(parents=True,exist_ok=True);shutil.copyfile(R/file,dst)
        for sub in ('thesis_png','thesis_pdf','numerical_sources'):(base/'figures'/sub).mkdir()
        env={**os.environ,'MPLCONFIGDIR':str(base/'cache'),'PYTHONDONTWRITEBYTECODE':'1'}
        subprocess.run([sys.executable,'-B',str(base/'figures/plot.py')],env=env,check=True,cwd=base)
        out=[]
        for f in records:
            eq={key:(digest(R/f[key])==digest(base/f[key])) for key in ('png','pdf','numbers')}
            norm=pdf_body(R/f['pdf'])==pdf_body(base/f['pdf'])
            if not(eq['png'] and eq['numbers'] and norm):raise ValueError((f['figure'],eq,norm))
            out.append(dict(figure=f['figure'],PNG_byte_equal=eq['png'],numeric_byte_equal=eq['numbers'],PDF_byte_equal=eq['pdf'],PDF_equal_except_CreationDate=norm))
    return dict(status='PASS',figures=out,renderer='Matplotlib analytical figures only, no simulation rendering',code_sha256=digest(R/'figures/plot.py'),native_steps=0)
if __name__=='__main__':print(json.dumps(check(),ensure_ascii=True))
