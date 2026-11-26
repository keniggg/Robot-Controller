"""Rebuild the seven technical figures from their frozen JSON sources; no simulation imports."""
import argparse
import json
import os
from pathlib import Path
import tempfile
import hashlib
ROOT=Path(__file__).resolve().parents[1]
from contextlib import ExitStack
def draw(data,outdir):
    import matplotlib.pyplot as plt
    import matplotlib.ticker as mt
    from matplotlib.patches import FancyBboxPatch
    p=data['plot']
    fig,ax=plt.subplots(figsize=(9.2, max(4.1,0.51*len(p.get('labels',[]))+2.0)))
    fig.subplots_adjust(left=.32,right=.93,top=.82,bottom=.20)
    ink='#18354a'; blue='#327093'; green='#237b69'; amber='#b67531'
    fig.text(.055,.93,data['title'],fontsize=17,color=ink,weight='bold')
    fig.text(.055,.865,data['subtitle'],fontsize=10,color=ink)
    y=list(range(len(p['labels'])))
    if data['kind']=='counts':
        bars=ax.barh(y,p['total'],height=.56,color='#d4e1e9')
        ax.barh(y,p['passed'],height=.33,color=green)
        for i,(n,m) in enumerate(zip(p['passed'],p['total'])):
            ax.annotate(f'{n} / {m}',(m,i),xytext=(5,0),textcoords='offset points',va='center',size=9)
        ax.set_xlim(0,max(p['total'])*1.23);ax.xaxis.set_major_locator(mt.MaxNLocator(integer=True))
        ax.set_xlabel(p['axis'])
    elif data['kind']=='time':
        times=p['ms']
        ax.hlines(y,0,times,color='#bdd2df',linewidth=1)
        ax.scatter(times,y,c=blue,s=35,zorder=2)
        xmax=max(max(times),.01)
        for i,v in enumerate(times):
            ax.annotate(f'{v:.3f}',(v,i),xytext=(5,0),textcoords='offset points',va='center',size=8)
        ax.set_xlim(-xmax*.04,xmax*1.21);ax.set_xlabel(p['axis'])
    else:
        ax.set_xlim(0,1);ax.set_xticks([])
        for i,detail in enumerate(p['details']):
            ax.add_patch(FancyBboxPatch((.015,i-.29),.95,.58,boxstyle='round,pad=0.015',
                         facecolor='#eaf1f4' if i%2==0 else '#eff5f2',edgecolor='none'))
            ax.text(.035,i,detail,va='center',fontsize=9,color=ink)
    ax.set_yticks(y);ax.set_yticklabels(p['labels'],fontsize=9);ax.set_ylim(len(y)-.35,-.65)
    for edge in ('top','left','right'):ax.spines[edge].set_visible(False)
    ax.tick_params(axis='y',length=0,pad=8)
    fig.text(.055,.048,data['footnote'],fontsize=8,color='#385264')
    for ext in ('png','pdf'):
        dest=outdir/('thesis_'+ext)/(data['id']+'.'+ext);dest.parent.mkdir(exist_ok=True,parents=True)
        fig.savefig(str(dest),dpi=170,bbox_inches='tight')
    plt.close(fig)
def main():
    ap=argparse.ArgumentParser();ap.add_argument('--root',type=Path,default=ROOT/'figures');a=ap.parse_args()
    with tempfile.TemporaryDirectory() as c:
        os.environ['MPLCONFIGDIR']=c;os.environ['MPLBACKEND']='Agg'
        for p in sorted((a.root/'numerical_sources').glob('fig*.json')):
            draw(json.loads(p.read_bytes()),a.root)
if __name__=='__main__':main()
