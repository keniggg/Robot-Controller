"""Render prediction-only M3 recovery and Q2 pixel votes from hashed numerical rasters."""
import hashlib
import json
from pathlib import Path
from tempfile import TemporaryDirectory
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.colors import ListedColormap
from matplotlib.patches import Patch
import numpy as np

ROOT=Path(__file__).resolve().parents[1]
FIG=ROOT/'figures'
NAME='F04_m3_q2_support'
def sha(p):
    return hashlib.sha256(p.read_bytes()).hexdigest()
def render(source, png, pdf):
    s=json.loads(source.read_text())
    fig,axes=plt.subplots(len(s['rows']),4,figsize=(11.8,7.4),layout='constrained')
    colors=['#f4f4f1','#6a8095','#f4ac48','#248c85','#bd766b','#5963a5']
    maps=[[colors[0],colors[1],colors[2]],[colors[0],colors[1],colors[3]],
        [colors[0],colors[1],colors[5]],[colors[0],colors[3],colors[4],colors[5]]]
    for rn, obj in enumerate(s['rows']):
        p=ROOT/obj['raster']
        assert sha(p)==obj['sha256']
        with np.load(p,allow_pickle=False) as z:
            v,u=obj['ylim'],obj['xlim']
            def show(aa):
                return aa[v[0]:v[1],u[0]:u[1]]
            groups=[z['m0'].astype('uint8')+2*z['joint'],z['m0'].astype('uint8')+2*z['appearance'],
                    z['m0'].astype('uint8')+2*z['geometry'],z['votes_within_m3']]
            for ci,(ax,group) in enumerate(zip(axes[rn],groups)):
                cm=ListedColormap(maps[ci])
                ax.imshow(show(group),cmap=cm,vmin=-.5,vmax=len(maps[ci])-.5,interpolation='nearest')
                ax.set_xticks([]);ax.set_yticks([])
                for sp in ax.spines.values():sp.set_visible(False)
        axes[rn,0].set_ylabel('f'+str(obj['frame_id'])+'\n'+obj['phase'],rotation=0,ha='right',va='center',fontsize=10)
        axes[rn,3].set_xlabel(obj['q2_label'],fontsize=9,labelpad=2)
    titles=['Base mask + M3 addition','Exterior appearance support','Exterior geometry support','Votes inside M3']
    for j,t in enumerate(titles):axes[0,j].set_title(t,fontsize=11)
    fig.suptitle('Pixel support after re-entry and at contact',weight='bold',fontsize=15)
    # A dedicated footer keeps the legend and provenance away from the rasters.
    fig.get_layout_engine().set(rect=(0,.13,1,.87),h_pad=.035,w_pad=.03)
    handles=[Patch(facecolor=colors[i],label=label) for i,label in ((1,'M0'),(2,'added to M0'),(3,'appearance / target'),
          (4,'context'),(5,'geometry / unassigned'))]
    fig.legend(handles=handles,ncol=5,frameon=False,loc='lower center',bbox_to_anchor=(.53,.048),fontsize=9)
    fig.text(.51,.025,'offline detector diagnostic   ·   frozen model   ·   simulation-derived   ·   same physical source',
             ha='center',size=8)
    fig.savefig(png,dpi=170)
    fig.savefig(pdf,metadata={'CreationDate':None,'ModDate':None})
    plt.close(fig)
def main():
    import csv
    rows=list(csv.DictReader((ROOT/'contact_q2_pixel_audit.csv').open(encoding='utf-8-sig')))
    cases={303:'anchor',304:'tracker',975:'anchor',1411:'contact'}
    index=[]
    for r in rows:
        i=int(r['frame_id'])
        if r['method']!='V1' or i not in cases:continue
        rel=r['independent_reference_pixel_audit'];p=ROOT/rel
        with np.load(p,allow_pickle=False) as z:
            y,x=np.nonzero(z['m3']|z['search'])
            h,w=z['m3'].shape
        index.append(dict(frame_id=i,method='V1',phase=cases[i],raster=rel,sha256=sha(p),
           xlim=[max(0,int(x.min())-4),min(w,int(x.max())+5)],ylim=[max(0,int(y.min())-4),min(h,int(y.max())+5)],
           q2_label=f"{r['q2']}   ·   {100*float(r['q2_target_fraction']):.1f}% target"))
    src=FIG/'numerical_sources'/(NAME+'.json')
    src.write_text(json.dumps(dict(scope='independent crops of each exposure; all four columns of a row use the same original pixels; V1 data; no supervision',rows=index),indent=2)+'\n')
    png=FIG/'thesis_png'/(NAME+'.png');pdf=FIG/'thesis_pdf'/(NAME+'.pdf')
    render(src,png,pdf)
    with TemporaryDirectory(dir=FIG) as tmp:
        a=Path(tmp)/png.name;b=Path(tmp)/pdf.name
        render(src,a,b)
        assert sha(a)==sha(png) and sha(b)==sha(pdf)
    (ROOT/'results/q2/figure_receipt.json').write_text(json.dumps(dict(byte_exact_rebuild=True,
            identity={str(p.relative_to(ROOT)):sha(p) for p in (png,pdf,src,Path(__file__))}),indent=2)+'\n')
if __name__=='__main__':
    main()
