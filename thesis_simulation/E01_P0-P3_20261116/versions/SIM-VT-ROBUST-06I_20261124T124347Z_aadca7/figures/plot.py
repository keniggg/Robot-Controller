"""Rebuild offline technical figures. Only JSON plot data are read."""
import argparse
import json
from pathlib import Path
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.colors import ListedColormap,BoundaryNorm
from matplotlib.patches import Patch

ROOT = Path(__file__).resolve().parent
COLORS = ['#d7dee2','#a84231','#efe1b9','#217569']
TEXT = '#26353c'

def render(path,dest):
    d=json.loads(path.read_text(encoding='utf-8'))
    fig, ax=plt.subplots(figsize=(9.6,d.get('height',5.4)))
    fig.subplots_adjust(left=d.get('left',.32),right=.96,top=.82,bottom=.22)
    fig.suptitle(d['title'],fontsize=17,fontweight='bold',color=TEXT,x=.045,y=.96,ha='left')
    fig.text(.045,.885,d['subtitle'],fontsize=10,color=TEXT)
    kind=d['kind']
    if kind=='matrix':
        values=np.array(d['values'])
        ax.imshow(values,cmap=ListedColormap(COLORS),norm=BoundaryNorm([-.5,.5,1.5,2.5,3.5],4),aspect='auto')
        ax.set_xticks(range(len(d['columns'])));ax.set_xticklabels(d['columns'])
        ax.set_yticks(range(len(d['labels'])));ax.set_yticklabels(d['labels'])
        for i,row in enumerate(d['cell_text']):
            for j,v in enumerate(row):
                ax.text(j,i,v,va='center',ha='center',fontsize=9,color='white' if values[i,j] in (1,3) else TEXT)
        ax.tick_params(length=0,pad=7)
    elif kind=='bars':
        y=np.arange(len(d['labels']))
        ax.barh(y,d['values'],height=.53,color='#387b77')
        ax.set_yticks(y);ax.set_yticklabels(d['labels']);ax.invert_yaxis()
        for yy,v in zip(y,d['values']):
            ax.annotate(f'{v:,}',(v,yy),xytext=(4,0),textcoords='offset points',va='center',fontsize=10)
        ax.margins(x=.16);ax.grid(axis='x',alpha=.22);ax.set_axisbelow(True)
        ax.set_xlabel(d['axis'])
    elif kind=='distances':
        x=np.arange(len(d['distance_m']))
        y=1000*np.array(d['distance_m'])
        ax.scatter(x,y,s=13,color='#6d7c87',label='Frozen reference');i=int(y.argmin())
        ax.scatter([i],[y[i]],s=40,color='#a84231');ax.annotate(f'{y[i]:.3f} mm · {d["minimum_pair"]}',(i,y[i]),xytext=(8,14),textcoords='offset points',fontsize=9)
        ax.set_xlabel('Pair index in the signed roster');ax.set_ylabel('Reference distance (mm)')
        ax.grid(alpha=.2);ax.legend(frameon=False)
    elif kind=='timeline':
        y=np.arange(len(d['events']))
        times=d['elapsed_ms']
        ax.plot(times,y,marker='o',color='#217569')
        for x,yy in zip(times,y):
            ax.annotate(f'{x:.3f} ms',(x,yy),xytext=(8,0),textcoords='offset points',va='center')
        ax.set_ylim(len(y)-.5,-.5);ax.set_xlim(-.5,max(times)*1.55)
        ax.set_yticks(y);ax.set_yticklabels(d['events']);ax.set_xlabel('Elapsed since PREPARED (ms), same host CLOCK_MONOTONIC')
        ax.grid(axis='x',alpha=.25)
    else: raise ValueError(kind)
    for s in ax.spines.values(): s.set_visible(False)
    fig.text(.045,.055,d['footnote'],fontsize=9,color=TEXT,va='bottom',linespacing=1.4)
    for ext in ('png','pdf'):
        folder=dest/('thesis_'+ext);folder.mkdir(parents=True,exist_ok=True)
        options={'dpi':165} if ext=='png' else {'metadata':{'CreationDate':None,'ModDate':None}}
        fig.savefig(folder/(path.stem+'.'+ext),**options)
    plt.close(fig)

if __name__=='__main__':
    p=argparse.ArgumentParser();p.add_argument('--output',type=Path,default=ROOT)
    dest=p.parse_args().output
    for f in sorted((ROOT/'numerical_sources').glob('*.json')): render(f,dest)
