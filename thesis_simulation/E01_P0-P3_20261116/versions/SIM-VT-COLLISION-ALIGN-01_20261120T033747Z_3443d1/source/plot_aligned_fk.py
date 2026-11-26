"""Render the ten-link measured CAD correspondences; no collision or simulation."""
import argparse
import csv
import hashlib
import json
from pathlib import Path

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import numpy as np


def ref(p, root):
    try:
        name=p.resolve().relative_to(root.resolve()).as_posix()
    except ValueError:
        name=str(p)
    return dict(path=name,sha256=hashlib.sha256(p.read_bytes()).hexdigest(),bytes=p.stat().st_size)


def plot(a):
    with a.csv.open(encoding='utf-8',newline='') as f:
        rows=list(csv.DictReader(f))
    d=json.loads(a.receipt.read_bytes())
    labels=[r['link'] for r in rows]
    if len(set(labels))!=10 or d['triangle_representation_preflight']!='PASS':
        raise ValueError('missing aligned actual source')
    fk=[float(r['link_origin_delta_um']) for r in rows]
    angles=[float(r['link_rotation_delta_urad']) for r in rows]
    bounds=[d['signed_envelope']['per_link_m'][k]*1e6 for k in labels]
    z=np.arange(len(rows))
    cols=['#d29433' if k=='Grasp_base' else '#365f8e' for k in labels]
    fig, ax=plt.subplots(1,3,figsize=(12.2,4.45),sharey=True)
    values=(fk,angles,bounds)
    xlabels=('Frame translation (μm)','Frame rotation (μrad)','Triangle displacement bound (μm)')
    for j in range(3):
        ax[j].barh(z,values[j],color=cols,alpha=.9,height=.59)
        ax[j].set_xlabel(xlabels[j],fontsize=10)
        ax[j].grid(axis='x',alpha=.24,lw=.65)
        ax[j].set_axisbelow(True)
        ax[j].spines[['top','right']].set_visible(False)
        for i,v in enumerate(values[j]):
            if v>1e-5:
                ax[j].text(v+.015*max(values[j]),i,f'{v:.3f}',va='center',fontsize=8)
        ax[j].set_xlim(0,1.22*max(values[j]))
    ax[0].set_yticks(z,labels)
    ax[0].invert_yaxis()
    fig.suptitle('Exact joint readback; source-aligned collision triangles',fontsize=14,fontweight='bold')
    fig.text(.5,.015,'Frozen SETTLE-03 step 128 · MuJoCo 3.2.3 and MoveIt 1.1.16 · Bounds do not cover convex-hull semantics.',ha='center',fontsize=9)
    fig.tight_layout(rect=[0,.055,1,.942])
    stem='COLLISION-ALIGN-01_fk_triangle_alignment'
    files=[]
    for ext in ('png','pdf'):
        p=a.out/f'figures/thesis_{ext}'/f'{stem}.{ext}'
        p.parent.mkdir(parents=True,exist_ok=True)
        meta={'CreationDate':None,'ModDate':None} if ext=='pdf' else {'Software':'collisionalign01'}
        fig.savefig(p,dpi=190,metadata=meta)
        files.append(p)
    plt.close(fig)
    audit=a.out/'audit/fk_triangle_figure.json'
    audit.parent.mkdir(parents=True,exist_ok=True)
    audit.write_text(json.dumps(dict(id=stem,source_group_id=d['source_run_id'],scope='real FK and source meshes, not FCL result',
             inputs=[ref(p,a.out) for p in (a.csv,a.receipt)],outputs=[ref(p,a.out) for p in files],
             generator=ref(Path(__file__),a.out)),ensure_ascii=False,indent=2)+'\n',encoding='utf-8')


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__)
    for k in ('csv','receipt','out'):
        p.add_argument('--'+k,type=Path,required=True)
    plot(p.parse_args())
