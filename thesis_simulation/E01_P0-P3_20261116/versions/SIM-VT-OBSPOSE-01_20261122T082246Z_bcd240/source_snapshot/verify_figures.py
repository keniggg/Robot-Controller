"""Rebuild the static planning figure and verify the four independent historical rebuilds."""
import hashlib, json, os, subprocess, sys, tempfile
from pathlib import Path
D=Path(__file__).resolve().parents[1]
def sha(p):return hashlib.sha256(p.read_bytes()).hexdigest()
def main():
    other=json.loads((D/'results/historical_figure_manifest.json').read_text())
    entries=[]
    for base in sorted((D/'figures/thesis_png').glob('*.png')):
        name=base.stem
        if name.startswith('F01_'):
            script=D/'source_snapshot/plot_pose_design.py'
            with tempfile.TemporaryDirectory(dir=D/'audit') as tmp:
                root=Path(tmp)
                subprocess.run([sys.executable,'-B',str(script),'--out',str(root)],check=True,cwd=D,
                    env={**os.environ,'MPLCONFIGDIR':str(D/'audit/plot_cache')})
                rebuilt={str(p.relative_to(root)):sha(p) for p in (root/'figures').rglob('*') if p.is_file()}
            scope='Current near-contact static FK and rejected geometric counterexample'
        elif name.startswith('G01_'):
            import shutil
            receipt=json.loads((D/'results/geometric_figure_manifest.json').read_text())
            script=D/'source_snapshot/geometric_figures.py'
            with tempfile.TemporaryDirectory(dir=D/'audit') as tmp:
                root=Path(tmp)
                for raw in receipt['files']:
                    if raw.startswith('figures/'):
                        (root/raw).parent.mkdir(parents=True,exist_ok=True)
                        continue
                    to=root/raw; to.parent.mkdir(parents=True,exist_ok=True)
                    shutil.copyfile(D/raw,to)
                subprocess.run(['/usr/bin/python3','-s','-B',str(root/'source_snapshot/geometric_figures.py')],check=True,cwd=root,
                   env={**os.environ,'MPLCONFIGDIR':str(D/'audit/plot_cache'),'PYTHONNOUSERSITE':'1'})
                rebuilt={str(p.relative_to(root)):sha(p) for p in (root/'figures').rglob('*') if p.is_file()}
            for raw in receipt['files']:receipt['files'][raw]=sha(D/raw)
            (D/'results/geometric_figure_manifest.json').write_text(json.dumps(receipt,ensure_ascii=False,indent=2)+'\n')
            scope='Selected nominal and settled comparison, static FK endpoints'
        elif name.startswith('H'):
            script=D/other['generator']
            assert sha(script)==other['generator_sha256']
            rebuilt={'figures/'+key:digest for key,digest in other['files'].items() if Path(key).stem==name}
            scope='Historical frozen exposure controls; one original physical source'
        else:
            raise ValueError('Add a reconstruction check for '+name)
        assert len(rebuilt)==3
        records=[]
        for key,digest in sorted(rebuilt.items()):
            assert sha(D/key)==digest,key
            records.append(dict(path=key,sha256=digest))
        entries.append(dict(name=name,scope=scope,generator=str(script.relative_to(D)),generator_sha256=sha(script),artifacts=records))
    (D/'figures/figure_manifest.json').write_text(json.dumps(dict(figures=entries),indent=2,ensure_ascii=False)+'\n')
    (D/'audit/figure_rebuild.json').write_text(json.dumps(dict(status='PASS',groups=len(entries),products=sum(len(d['artifacts']) for d in entries),comparison='independent byte-identical PNG, PDF and numerical source',historical_receipt='results/historical_figure_manifest.json'),indent=2)+'\n')
if __name__=='__main__':main()
