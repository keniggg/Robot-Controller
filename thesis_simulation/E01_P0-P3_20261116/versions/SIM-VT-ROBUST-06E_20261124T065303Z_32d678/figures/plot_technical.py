"""Rebuild an individual technical figure from its archived numerical source."""
import argparse,json
from pathlib import Path
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib import font_manager
import numpy as np
F=Path(__file__).resolve().parent
font=Path('/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc')
if font.exists():
    font_manager.fontManager.addfont(str(font))
    plt.rcParams['font.family']=[font_manager.FontProperties(fname=str(font)).get_name(),'DejaVu Sans']
plt.rcParams.update({'axes.unicode_minus':False,'pdf.fonttype':42,'font.size':9.5,'axes.spines.top':False,'axes.spines.right':False})
C=['#226D88','#C46B34','#237D60','#7E5393','#667786','#B6535D']
def series(rows,key):
    return np.array([float(x[key]) if x.get(key) not in ('',None) else np.nan for x in rows])
def numeric(a):
    return np.asarray(a,dtype=float)
def axis(ax,labelx,labely):
    ax.set_xlabel(labelx);ax.set_ylabel(labely);ax.grid(axis='y',color='#d5dfe3',alpha=.65,linewidth=.65);ax.set_axisbelow(True)
def render(path):
    s=json.loads(path.read_text());idx=s['number']; d=s['data']
    fig=plt.figure(figsize=(9.5,5.5));fig.subplots_adjust(left=.11,right=.97,top=.85,bottom=.23)
    fig.text(.065,.955,f"{idx:02d}    {s['title']}",size=16,weight='bold',va='top')
    fig.text(.066,.091,s['caption'],size=9,va='bottom',color='#344C58')
    if idx==1:
        left,right=fig.subplots(1,2);fig.subplots_adjust(wspace=.42,left=.16,right=.94)
        keys=d['names'];y=np.arange(len(keys));c=[C[j%len(C)] for j in range(len(keys))]
        a=left.barh(y,d['at_freeze'],color=c);b=right.barh(y,d['latest_ms'],color=c);left.bar_label(a,padding=3);right.bar_label(b,padding=3)
        left.set_xlim(0,247);right.set_xlim(0,max(d['latest_ms'])*1.20);left.set_yticks(y,keys);right.set_yticks(y,keys)
        left.invert_yaxis();right.invert_yaxis();axis(left,'冻结时已入集合的参考行 / 247','');axis(right,'全体参考行的最迟持续入集 / ms','')
    elif idx==2:
        panels=fig.subplots(2,4,sharey=True);fig.subplots_adjust(wspace=.18,hspace=.55,bottom=.28)
        for i,(ax,(key,row)) in enumerate(zip(panels.flat,d['by_strip'].items())):
            for cell in row:
                col=C[2] if cell['status'] in ('PASS','EMPTY_PROVED','CERTIFIED') else C[0]
                ax.plot([cell['lo']*1e6,cell['hi']*1e6],[cell['depth']]*2,c=col,lw=1.5,solid_capstyle='butt')
                if cell['depth']>0:
                    ax.plot(cell['lo']*1e6,cell['depth'],marker='|',ms=3.5,c='#a8b9c2',lw=0)
            ax.set_title(str(key),fontsize=9);ax.ticklabel_format(axis='x',style='plain',useOffset=False);ax.tick_params(axis='x',labelrotation=20,labelsize=7);ax.locator_params(axis='x',nbins=3)
            if i%4==0:ax.set_ylabel('细分深度')
        fig.text(.49,.175,'双指共同位移 qL + qR / µm',ha='center',fontsize=9)
    elif idx==3:
        left,right=fig.subplots(1,2);fig.subplots_adjust(wspace=.31)
        for i,(key,ar) in enumerate(d['series'].items()):
            vals=numeric(ar);vals=vals[np.isfinite(vals)&(vals>0)]
            if len(vals):
                vals.sort();left.step(vals,np.arange(1,len(vals)+1)/len(vals),where='post',c=C[i],marker='o' if len(vals)<=5 else None,ms=3.5,label=key.replace('A_','A·1/'))
        if left.lines:left.set_xscale('log');left.axvline(1,c='#999999',ls=':',lw=1);left.legend(fontsize=8)
        axis(left,'条件代价上界 / 相应预算（对数）','累积单元比例')
        right.bar(['有限原生上界','缺少原生上界'],d['native_counts'],color=[C[2],C[1]])
        axis(right,'原生整步余项','可行终端叶数');right.bar_label(right.containers[0],padding=2)
    elif idx==4:
        a=fig.add_subplot();rows=d['rows'];x=series(rows,'prefix')
        a.plot(x,series(rows,'entry_s')*1000,c=C[0],label='最迟首次进候选集')
        a.plot(x,series(rows,'terminal_hold_end_s')*1000,c=C[1],label='有限终端保持窗末端')
        a.legend(loc='center right');axis(a,'STOP 前缀序号','冻结后数学边界时间 / ms')
    elif idx==5:
        a=fig.add_subplot();rows=d['rows'];x=series(rows,'branch')
        for i,(key,name) in enumerate([('arm_dwell_s','臂满足连续诊断'),('finger_dwell_s','指满足连续诊断'),('all_settled_s','规定保持完成')]):
            a.plot(x,series(rows,key)*1000,label=name,c=C[i],linestyle=['-','--',':'][i],linewidth=1.7)
        a.legend(loc='center right');axis(a,'分支序号（同一前缀可有两条）','冻结后数学边界时间 / ms')
    elif idx==6:
        a=fig.add_subplot();vals=np.array(d['counts']);x=np.arange(4)
        for i in range(2):
            bars=a.bar(x+(i-.5)*.36,vals[i],.35,label=f'在途积分偏移 {i}',color=C[i]);a.bar_label(bars,padding=2)
        a.set_ylim(0,max(vals.ravel())*1.18);a.set_xticks(x,['冻结时入集','原保持窗均入集','有限终端保持','完整不变性']);a.legend(ncol=2);axis(a,'每种在途情形的分母为 493','情形数')
    elif idx==7:
        a=fig.add_subplot();swatches=list(d['series'])
        for i,key in enumerate(swatches):
            v=np.sort(numeric(d['series'][key]));a.step(v,np.arange(1,len(v)+1)/len(v),where='post',label=f'{key}，n={len(v)}',color=C[i])
        axis(a,'同一软件单调时钟的实际延迟 / µs','经验累积分布');a.legend(loc='lower right')
    elif idx==8:
        a=fig.add_subplot();r=d['rows'];t=series(r,'t_s')
        a.plot(t,series(r,'j1_reference_relative_rad')*1e3,c=C[0],label='冻结参考');a.plot(t,series(r,'j1_feedback_relative_rad')*1e3,c=C[1],ls='--',label='离散数学映射的状态')
        axis(a,'名义轨迹时间 / s','Joint1 相对角度 / mrad');a.legend()
    elif idx==9:
        l,r=fig.subplots(1,2);fig.subplots_adjust(wspace=.34);t=series(d['rows'],'source_sim_s')
        l.fill_between(t,series(d['rows'],'j1_min_relative_rad')*1e3,series(d['rows'],'j1_max_relative_rad')*1e3,color=C[0],alpha=.34,label='冻结后有限图中的最小至最大值')
        l.plot(t,series(d['rows'],'j1_cmd_delta_rad')*1e3,c=C[0],label='冻结时参考',lw=1);l.legend(fontsize=7)
        axis(l,'停止参考源时间 / s','Joint1 相对角度 / mrad')
        r.plot(t,series(d['rows'],'j1_max_abs_extra_after_freeze_rad')*1e3,color=C[1]);axis(r,'停止参考源时间 / s','冻结后最大附加角位移 / mrad')
    elif idx==10:
        a=fig.add_subplot(); x=np.arange(4)
        for i,k in enumerate(['unique_exposures','q1_present','q2_present','m3_scored']):
            v=[r[k] for r in d['rows']]; bars=a.bar(x+(i-1.5)*.19,v,.18,color=C[i],label=['原始曝光','Q1有记录','Q2有记录','M3有IoU'][i])
            a.bar_label(bars,rotation=90,padding=2,fontsize=7)
        a.set_xticks(x,['CONTACT-COOBS','M3-ONLINE','M3-INDEP','M3-REAPPEAR']);a.set_ylim(0,1800);a.legend(ncol=4,fontsize=8);axis(a,'历史在线 rollout（4 次，3 个来源组）','唯一曝光数 / 帧')
    for ext,sub in [('png','thesis_png'),('pdf','thesis_pdf')]:
        target=F/sub;target.mkdir(exist_ok=True);meta={'CreationDate':None,'ModDate':None} if ext=='pdf' else {'Software':'Matplotlib'}
        fig.savefig(target/(path.stem+'.'+ext),dpi=180,metadata=meta)
    plt.close(fig)
if __name__=='__main__':
    ap=argparse.ArgumentParser();ap.add_argument('ids',nargs='*');args=ap.parse_args()
    for path in sorted((F/'numerical_sources').glob('F*.json')):
        if not args.ids or path.stem in args.ids:render(path)
