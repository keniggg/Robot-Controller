"""Thesis figure from raw native-derived clearance, no solver execution."""
import argparse
import csv
import hashlib
import json
from pathlib import Path
import matplotlib
matplotlib.use('Agg')
from matplotlib import pyplot as plt

def ref(p,root):
    try:key=str(p.resolve().relative_to(root.resolve()))
    except ValueError:key=str(p.resolve())
    return dict(path=key,sha256=hashlib.sha256(p.read_bytes()).hexdigest(),bytes=p.stat().st_size)

def main(root,out):
    inp=root/'results/native_fcl_clearance.csv'
    verdict=root/'results/native_static_fcl_verdict.json'
    data=list(csv.DictReader(inp.open()))
    v=json.loads(verdict.read_bytes())
    assert v['status']=='SAME_STATE_NATIVE_FCL_PASS' and len(data)==2
    fig,ax=plt.subplots(figsize=(9.0,4.7))
    for iy, row in enumerate(data[::-1]):
        x=float(row['native_clearance_m'])*1000
        y=float(row['triangle_fk_envelope_m'])*1000
        ax.plot([y,x],[iy]*2,color='#d6dee6',lw=2,zorder=1)
        ax.scatter(y,iy,c='#c07931',marker='D',s=69,label='Matched-triangle FK envelope' if iy==0 else None,zorder=2)
        ax.scatter(x,iy,c='#166779',marker='o',s=95,label='Native FCL minimum distance' if iy==0 else None,zorder=3)
        ax.annotate(f'{y*1000:.3f} µm',(y,iy),xytext=(0,11),textcoords='offset points',ha='center',color='#8c520e')
        ax.annotate(f'{x:.3f} mm',(x,iy),xytext=(0,11),textcoords='offset points',ha='center',color='#0e4a57')
    ax.set(xscale='log',xlim=(.00014,270.),ylim=(-.39,1.38),xlabel='Distance (mm, logarithmic scale)',
           yticks=[0,1],yticklabels=['Robot self\nLink1 — Link4','Robot–world\nLink8 — worktop'])
    ax.grid(axis='x',which='major',alpha=.28,zorder=0)
    ax.spines['top'].set_visible(False);ax.spines['right'].set_visible(False)
    ax.legend(frameon=False,loc='upper center',bbox_to_anchor=(.5,-.18),ncol=2)
    fig.suptitle('Static native FCL clearance at archived state 128',fontsize=15,color='#172536')
    fig.text(.54,.031,'Same measured-camera triangle mesh • 1 collision query • 0 reported contacts\n'
                      'World–world and MuJoCo convex-hull FCL checks were not run.',ha='center',
             fontsize=9,color='#425367')
    fig.subplots_adjust(left=.23,right=.95,top=.82,bottom=.31)
    paths=[]
    for ext in ('png','pdf'):
        p=out/f'figures/thesis_{ext}/COLLISION-ALIGN-01_native_fcl_clearance.{ext}'
        p.parent.mkdir(parents=True,exist_ok=True)
        fig.savefig(p,dpi=300,metadata={'CreationDate':None,'ModDate':None} if ext=='pdf' else {'Software':'Matplotlib'})
        q=ref(p,out); paths.append(q)
    plt.close(fig)
    a=out/'audit';a.mkdir(parents=True,exist_ok=True)
    with (a/'native_fcl_figure.json').open('x',encoding='utf-8') as f:
        f.write(json.dumps(dict(id='COLLISION-ALIGN-01_native_fcl_clearance',
            scope='actual single-query diagnostic; not motion',source=[ref(inp,root),ref(verdict,root)],
            outputs=paths,generator=ref(Path(__file__),root)),ensure_ascii=False,indent=2)+'\n')

if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('--root',type=Path,required=True);p.add_argument('--output',type=Path,required=True)
    a=p.parse_args();main(a.root,a.output)
