"""Render seven technical figures solely from each figure's archived, hash-pinned JSON input."""
import argparse
import hashlib
import json
import os
from pathlib import Path
import tempfile
import matplotlib
matplotlib.use('Agg')
from matplotlib import pyplot as plt
from matplotlib import font_manager
from matplotlib.ticker import MaxNLocator
import numpy as np

BASE=Path(__file__).resolve().parent
fonts={f.name for f in font_manager.fontManager.ttflist}
plt.rcParams.update({'font.family':'Noto Sans CJK JP' if 'Noto Sans CJK JP' in fonts else 'DejaVu Sans',
                     'axes.unicode_minus':False,'font.size':11,'pdf.fonttype':42,'axes.spines.top':False,
                     'axes.spines.right':False,'savefig.facecolor':'white'})
BLUE='#126682'; GREEN='#227958'; AMBER='#ad581f'; GREY='#545c63'; PALE='#e6f1f5'
def blank(ax):
    ax.set(xlim=(0,1),ylim=(0,1));ax.axis('off')
def filehash(p):
    return hashlib.sha256(p.read_bytes()).hexdigest()
def layout(fig,title,note):
    fig.suptitle(title, x=.075, y=.96, ha='left',fontsize=17,weight='bold',color='#16384a')
    fig.text(.075,.033,note,ha='left',fontsize=9,color=GREY)
    fig.subplots_adjust(left=.09,right=.96,top=.82,bottom=.19,wspace=.36,hspace=.55)

def transaction(fig,d):
    ax=fig.add_subplot(111);blank(ax)
    events=d['events']
    for k,(name,grp) in enumerate(d['stages']):
        col=k//7;row=k%7
        x=.005+col*.333;y=.94-row*.135
        surf=next(e for e in events if e['event']==name)
        ms=(surf['monotonic_ns']-events[0]['monotonic_ns'])*1e-6
        ax.text(x,y,f'{k+1:02d}   {grp}',color=BLUE,fontsize=11,weight='bold')
        ax.text(x+.039,y-.048,f'{name}  ·  +{ms:.2f} ms',color=GREY,fontsize=8)
    ax.set_title('软件替身记录的单调墙钟，序号为实际事务顺序',loc='left',fontsize=10,pad=13)

def budget(fig,d):
    ax=fig.add_subplot(111)
    names=d['labels'];t=np.arange(len(names))
    ax.step(t,d['substitute_available'],where='post',label='替身剩余调用预算',lw=3,color=BLUE)
    ax.step(t,d['native_budget'],where='post',label='本轮原生预算',lw=2,ls=':',color=AMBER)
    ax.scatter(t,d['substitute_available'],s=42,color=BLUE)
    for x,txt in d['annotations']:
        ax.annotate(txt,(x,d['substitute_available'][x]),xytext=(0,14 if d['substitute_available'][x]==0 else 10),textcoords='offset points',ha='center',fontsize=9)
    ax.set(xticks=t,xticklabels=names,yticks=[0,1],ylim=(-.2,1.5),ylabel='剩余次数');ax.legend(loc='upper right');ax.grid(axis='y',alpha=.22)

def stop(fig,d):
    ax=fig.add_subplot(111)
    for idx,item in enumerate(d['windows']):
        ax.plot([item[0],item[1]],[idx,idx],lw=9,color=[AMBER,BLUE,GREEN][idx],solid_capstyle='butt')
        ax.text((item[0]+item[1])/2,idx+.12,f'{item[0]:.3f} – {item[1]:.3f} s',ha='center')
    ax.set(yticks=[0,1,2],yticklabels=d['labels'],xlabel='合成反馈的模型时间（s）',ylim=(-.4,2.6),xlim=(-.012,.416))
    ax.axvline(.200,ls=':',color=GREY);ax.axvline(.202,ls=':',color=GREY);ax.axvline(.402,ls=':',color=GREY)
    ax.grid(axis='x',alpha=.2)

def state(fig,d):
    ax1,ax2=fig.subplots(1,2)
    ix=np.arange(8);labels=['J1','J2','J3','J4','J5','J6','左指','右指']
    units=np.array([1e3]*6+[1e6]*2)
    for vals,desc,color,m in [(d['pre'],'步前源值',BLUE,'o'),(d['post'],'替身步后',AMBER,'x')]:
        ax1.plot(ix,(np.array(vals[1:9])-np.array(d['reference']))*units,ls='none',marker=m,ms=8,color=color,label=desc)
    ax1.axhline(0,lw=1,color=GREY);ax1.set(title='实际坐标减冻结参考',ylabel='J1–J6 为 mrad，双指为 μm',xticks=ix,xticklabels=labels);ax1.legend()
    diff=np.abs(np.array(d['post'][17:25])-np.array(d['pre'][17:25]))
    ax2.bar(ix,diff*np.array([1e12]*8),color=GREEN)
    ax2.set(xticks=ix,xticklabels=labels,title='求解器 warmstart 的绝对变化',ylabel='数值单位为 1e-12 rad/s² 或 m/s²')
    for a in (ax1,ax2):a.grid(axis='y',alpha=.2)

def distances(fig,d):
    ax=fig.add_subplot(111)
    vals=np.array([r['frozen_m'] for r in d['pairs']])*1e3
    ids=np.arange(1,1+len(vals))
    ax.plot(ids,vals,lw=1.5,label='06F 封存静态 FCL',color=BLUE)
    ax.scatter(ids,[1000*r['post_m'] for r in d['pairs']],marker='x',s=14,alpha=.82,label='06G 合成步后证据字段',color=AMBER)
    ax.axhline(d['lower_m']*1e3,ls='--',lw=1.2,label='独立局部域几何下界',color=GREEN)
    i=vals.argmin();ax.annotate(d['pairs'][i]['a']+' / '+d['pairs'][i]['b'],(ids[i],vals[i]),xytext=(12,18),textcoords='offset points',fontsize=9)
    ax.set(xlabel='冻结几何对的编号（原清单顺序）',ylabel='表面净距（mm）');ax.legend(fontsize=9);ax.grid(alpha=.2)

def ellipse(fig,d):
    ax1,ax2=fig.subplots(1,2,gridspec_kw={'width_ratios':[1.22,1]})
    p=np.array(d['P_section']);l,U=np.linalg.eigh(p)
    th=np.linspace(0,2*np.pi,361);v=np.stack((np.cos(th),np.sin(th)))
    for rr,ls,color,lab in [(d['radius'],'-',BLUE,'A_R/32 边界'),(d['bound'],'--',AMBER,'后继范数上界的等值线')]:
        z=U @ ((rr/np.sqrt(l))[:,None]*v)
        ax1.plot(z[0]*1e6,z[1]*1e6,ls,lw=2,color=color,label=lab)
    ax1.set(xlabel='归一化 z1 × 1,000,000',ylabel='归一化 z2 × 1,000,000',title='固定另外 22 个坐标为零');ax1.legend(fontsize=8);ax1.grid(alpha=.2)
    ax2.barh([0,1],[d['bound'],d['radius']],color=[AMBER,BLUE],height=.42)
    ax2.set(yticks=[0,1],yticklabels=['后继上界','半径'],xlim=(.0309,.0314),xlabel='P 范数（局部放大）',title=f"严格余量 {d['radius']-d['bound']:.10f}")
    ax2.ticklabel_format(axis='x',style='plain',useOffset=False);ax2.xaxis.set_major_locator(MaxNLocator(3))
    for i,n in enumerate([d['bound'],d['radius']]):ax2.text(.03092,i,f'{n:.12f}',va='center',color='white',fontsize=9,weight='bold')

def faults(fig,d):
    ax=fig.add_subplot(111)
    rows=d['groups']; y=np.arange(len(rows))
    p=[r['passed'] for r in rows];fail=[r['total']-r['passed'] for r in rows]
    ax.barh(y,p,color=[GREY,GREY,BLUE,GREEN,AMBER,'#594686'][:len(rows)],height=.50)
    ax.barh(y,fail,left=p,color=AMBER,height=.50)
    for i,r in enumerate(rows):ax.text(r['total']+.4,i,f"{r['passed']} / {r['total']}",va='center',weight='bold')
    ax.set(yticks=y,yticklabels=[r['label'] for r in rows],xlabel='可核验断言或测试案例数',xlim=(0,max(r['total'] for r in rows)*1.22));ax.grid(axis='x',alpha=.18);ax.invert_yaxis()

PLOTS=[transaction,budget,stop,state,distances,ellipse,faults]
def render():
    manifest=[]
    for ind,p in enumerate(sorted((BASE/'numerical_sources').glob('0*.json'))):
        d=json.loads(p.read_text());n=d['number'];assert n==ind+1
        fig=plt.figure(figsize=(13.2,6.4 if n!=1 else 7.4))
        PLOTS[n-1](fig,d);layout(fig,d['title'],d['caption'])
        if n==7: fig.subplots_adjust(left=.255)
        if n==3: fig.subplots_adjust(left=.185)
        rel={}
        for ext in ['png','pdf']:
            out=BASE/('thesis_'+ext)/(p.stem+'.'+ext)
            fig.savefig(out,dpi=165,metadata={'Creator':'SIM-VT-ROBUST-06G'} if ext=='pdf' else {})
            rel[ext]=str(out.relative_to(BASE.parent));rel[ext+'_sha256']=filehash(out)
        plt.close(fig)
        manifest.append(dict(number=n,title=d['title'],numerical_source=str(p.relative_to(BASE.parent)),numbers_sha256=filehash(p),plot_script='figures/plot.py',plot_script_sha256=filehash(Path(__file__)),**rel))
    if len(manifest)!=7: raise ValueError('missing figure')
    (BASE/'figure_manifest.json').write_text(json.dumps(manifest,ensure_ascii=False,indent=2)+'\n')
if __name__=='__main__':render()
