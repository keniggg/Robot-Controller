"""Rebuild the plot files in a separate directory and compare their bytes."""
import csv
import os
import subprocess
import sys
import tempfile
from pathlib import Path
from archive_recovery import D,read,save,sha

here=D/'source_snapshot/figures_obs02.py'
factory=D/'source_snapshot/figure_sources.py'
frames=[]
with tempfile.TemporaryDirectory(prefix='fig_readback_',dir=D/'audit') as temp:
    result=subprocess.run([sys.executable,'-s','-B',str(here),'--output',temp],check=True,
              env={**os.environ,'OPENBLAS_NUM_THREADS':'1'},stdout=subprocess.PIPE,stderr=subprocess.PIPE)
    for p in sorted((D/'figures/numerical_sources').glob('F*.json')):
        obj=read(p)
        assert all(sha(D/name)==h for name,h in obj['sources'].items())
        products={}
        for fmt in ['png','pdf']:
            f=D/'figures'/('thesis_'+fmt)/(p.stem+'.'+fmt)
            rebuilt=Path(temp)/('thesis_'+fmt)/f.name
            assert sha(f)==sha(rebuilt) and f.stat().st_size>3000
            products[fmt]=dict(path=str(f.relative_to(D)),bytes=f.stat().st_size,sha256=sha(f))
        frames.append(dict(figure=p.stem,artifacts=products,numeric_source=dict(path=str(p.relative_to(D)),sha256=sha(p)),
            plotter=dict(path=str(here.relative_to(D)),sha256=sha(here)),input_generator=dict(path=str(factory.relative_to(D)),sha256=sha(factory)),
            source_files=obj['sources'],independent_plot_readback='byte-identical',scope=obj['scope']))
assert len(frames)==6
save('figures/figure_manifest.json',dict(figures=frames,includes_raw_camera_images=False))
save('audit/figure_rebuild.json',dict(groups=6,identical_png=6,identical_pdf=6,verified_numerical_sources=6))
print('Rebuilt and verified 6 PNG and 6 PDF files')
