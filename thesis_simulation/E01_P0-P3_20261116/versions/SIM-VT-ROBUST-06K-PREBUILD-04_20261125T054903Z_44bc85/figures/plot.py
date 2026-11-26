"""Offline rendering; the figure JSONs contain all values used for plotting."""
import argparse
import hashlib
import json
from datetime import datetime, timezone
from pathlib import Path
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib import font_manager
import numpy as np
from matplotlib.patches import FancyBboxPatch
from matplotlib.transforms import blended_transform_factory

BLUE="#146c80"
RED="#a43844"
GREEN="#286849"
AMBER="#96601a"
INK="#1b3340"
LIGHT="#566d77"
PALE="#f1f5f6"
STATUS={"PASS":GREEN,"PARTIAL":AMBER,"BLOCKED":RED,"UNBOUND":"#705585","NOT_TESTED":"#5c6875"}
PDF_DATE=datetime(2026,11,25,tzinfo=timezone.utc)
FONTS={f.name for f in font_manager.fontManager.ttflist}
CHINESE_FONT=next((name for name in ("Droid Sans Fallback","Microsoft YaHei","SimHei","Noto Sans CJK SC","Noto Sans CJK JP") if name in FONTS),None)
if not CHINESE_FONT:raise RuntimeError("需要可用的简体中文字体，例如 Noto Sans CJK。")
plt.rcParams.update({"font.family":["DejaVu Sans",CHINESE_FONT],"font.size":11,"axes.unicode_minus":False,"pdf.fonttype":42})
def sha(p):
    return hashlib.sha256(p.read_bytes()).hexdigest()
def blocks(ax,d):
    ax.axis('off')
    for i,card in enumerate(d['cards']):
        row,col=divmod(i,2);x=.015+col*.505;y=.53-row*.50
        face=card.get('color',BLUE)
        box=FancyBboxPatch((x,y),.463,.425,transform=ax.transAxes,boxstyle='round,pad=.009,rounding_size=.015',edgecolor='#dce4e7',facecolor=PALE)
        ax.add_patch(box)
        ax.text(x+.018,y+.327,card['name'],transform=ax.transAxes,weight='bold',fontsize=14,color=face)
        for j,t in enumerate(card['lines']):
            ax.text(x+.018,y+.229-j*.084,t,transform=ax.transAxes,fontsize=10.2,color=INK)
def event_table(ax,d):
    rows=d['rows']
    split=(len(rows)+1)//2
    ax.set_xlim(0,1);ax.set_ylim(-split,1.5);ax.axis('off')
    for panel,part in enumerate([rows[:split],rows[split:]]):
        x=panel*.51
        for idx,key in [(0,'序'),(.041,'事件'),(.436,'毫秒')]:
            ax.text(x+idx,1,key,fontsize=9,color=LIGHT,ha='right' if idx>.4 else 'left')
        for j,r in enumerate(part):
            y=-j
            ax.fill_between([x-.002,x+.478],[y-.44]*2,[y+.47]*2,color=PALE if j%2==0 else 'white',linewidth=0)
            ax.text(x,y,str(r['seq']),va='center',fontsize=9,color=LIGHT)
            ax.text(x+.041,y,r['name'],va='center',fontsize=9.6,color=INK)
            ax.text(x+.436,y,f"{r['ms']:.3f}",ha='right',va='center',fontsize=9,color=BLUE)
def timeline(ax,d):
    rows=d['rows'];ys=np.arange(len(rows))
    xx=[r['ms'] for r in rows];ax.plot(xx,ys,color='#7aa8b3',lw=1.4)
    for r,y in zip(rows,ys):
        color=RED if r.get('negative') else BLUE
        ax.scatter([r['ms']],[y],s=42,color=color,zorder=3)
        ax.annotate(r.get('annotation',''),(r['ms'],y),xytext=(8,-1),textcoords='offset points',va='center',fontsize=9,color=color)
    ax.set_yticks(ys,[r['name'] for r in rows]);ax.invert_yaxis()
    ax.set_xlim(-.045*max(xx),max(xx)*1.26);ax.set_xlabel(d.get('unit','相对首事件的单调墙钟时间 / ms'));ax.grid(axis='x',alpha=.18);clean(ax)
def bar(ax,d):
    rows=d['rows'];ys=np.arange(len(rows))
    for j,r in enumerate(rows):
        base=0
        for k,seg in enumerate(d['segments']):
            v=r['values'][k]
            ax.barh(j,v,left=base,height=.54,color=seg['color'],label=seg['name'] if j==0 else None)
            if v:ax.text(base+v/2,j,str(v),ha='center',va='center',c='white',weight='bold')
            base+=v
        ax.annotate(str(base),(base,j),xytext=(6,0),textcoords='offset points',va='center',c=INK)
    ax.set_yticks(ys,[r['name'] for r in rows]);ax.invert_yaxis();ax.set_xlabel(d['unit'])
    ax.legend(loc='upper right',bbox_to_anchor=(1,1.13),ncol=len(d['segments']),frameon=False,fontsize=9)
    ax.set_xlim(0,max(sum(r['values']) for r in rows)*1.20);ax.grid(axis='x',alpha=.13);clean(ax)
def clean(ax):
    ax.spines[['top','right','left']].set_visible(False);ax.set_axisbelow(True);ax.tick_params(axis='y',length=0,pad=8)
def matrix(ax,d):
    rows=d['rows'];ax.set_xlim(0,1);ax.set_ylim(-len(rows),0);ax.axis('off')
    for i,r in enumerate(rows):
        y=-i-.5
        ax.axhspan(-i-1,-i,color=PALE if i%2==0 else 'white')
        ax.text(.015,y,r['name'],va='center',fontsize=11.5,color=INK)
        ax.text(.293,y,r['status'],va='center',fontsize=10.5,weight='bold',color=STATUS[r['status']])
        ax.text(.433,y,r['description'],va='center',fontsize=9,color=LIGHT)
def draw(d,path,out):
    kind=d['kind'];fig,ax=plt.subplots(figsize=(13.4,7.85))
    left=.29 if kind in ('timeline','bars') else .045
    fig.subplots_adjust(left=left,right=.96,bottom=.155,top=.80)
    fig.suptitle(d['title'],x=.04,y=.965,ha='left',fontsize=21,weight='bold',color=INK)
    fig.text(.042,.879,d['subtitle'],fontsize=12,color=LIGHT)
    {'blocks':blocks,'timeline':timeline,'bars':bar,'table':event_table,'matrix':matrix}[kind](ax,d)
    fig.text(.042,.049,d['footnote'],fontsize=10.5,color=LIGHT)
    for ext in ('png','pdf'):
        dest=out/('thesis_'+ext);dest.mkdir(parents=True,exist_ok=True)
        kw={'metadata':{'CreationDate':PDF_DATE,'ModDate':PDF_DATE}} if ext=='pdf' else {}
        fig.savefig(dest/(path.stem+'.'+ext),dpi=150,facecolor='white',**kw)
    plt.close(fig)
if __name__=="__main__":
    p=argparse.ArgumentParser();p.add_argument('--root',type=Path,default=Path(__file__).resolve().parent);p.add_argument('--output',type=Path)
    args=p.parse_args();root=args.root.resolve();out=(args.output or root).resolve()
    files=sorted((root/'numerical_sources').glob('*.json'))
    if len(files)!=8:raise RuntimeError('expected eight verified chart numerical sources')
    for path in files:
        d=json.loads(path.read_bytes());draw(d,path,out)
