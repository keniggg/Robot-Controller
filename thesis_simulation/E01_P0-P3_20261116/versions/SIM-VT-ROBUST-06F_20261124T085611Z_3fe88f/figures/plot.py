"""Rebuild offline analytical figures from the authenticated 06F numerical evidence."""
import os,sys,json
from pathlib import Path
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.ticker import MaxNLocator,PercentFormatter
from matplotlib import font_manager
import numpy as np
R=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(R/'audit'))
from common import *
FIG=R/'figures'
for path in ('/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc','/usr/share/fonts/truetype/wqy/wqy-zenhei.ttc'):
    if Path(path).exists():
        fp=font_manager.FontProperties(fname=path);plt.rcParams['font.sans-serif']=[fp.get_name(),'DejaVu Sans'];break
plt.rcParams.update({'pdf.fonttype':42,'axes.unicode_minus':False,'font.size':10,'axes.spines.right':False,'axes.spines.top':False,'axes.grid':True,'grid.alpha':.18})
blue='#245782';orange='#bf591e';green='#14745a';gray='#8c97a2'
ledger=[]
def archive(name,fig,source_paths,series,caption):
    fig.subplots_adjust(left=.15,right=.96,top=.86,bottom=.18)
    fig.text(.02,.02,'SIM-VT-ROBUST-06F  ·  离线分析 / 禁步预检',fontsize=8,color='#424b54')
    numeric=FIG/'numerical_sources'/(name+'.json')
    numeric.write_text(json.dumps(dict(caption=caption,series=series,inputs={p:digest(R/p) for p in source_paths}),ensure_ascii=False,indent=2,allow_nan=False)+'\n')
    row=dict(figure=name,caption=caption,script='figures/plot.py',script_sha256=digest(__file__))
    for k,p in (('numbers',numeric),('png',FIG/'thesis_png'/(name+'.png')),('pdf',FIG/'thesis_pdf'/(name+'.pdf'))):
        if k!='numbers':fig.savefig(p,dpi=215,bbox_inches='tight',pad_inches=.12)
        row[k]=p.relative_to(R).as_posix();row[k+'_sha256']=digest(p)
    ledger.append(row);plt.close(fig)
def canvas(title):
    f,a=plt.subplots(figsize=(8.4,4.4));f.suptitle(title,x=.15,ha='left',fontsize=14,fontweight='bold');return f,a
def make():
    p='terminal_invariance/strip5_interval_manifest.json';d=get(R/p);f,a=canvas('八个原始条带与双指坐标和的可达范围')
    for t in d['intervals']:
        lo,hi=np.array(t['previous_interval_m'])*1e6;i=t['strip_id']
        a.plot([lo,hi],[i,i],lw=6,color=gray if t['empty_exact'] else blue,solid_capstyle='butt')
    lo,hi=np.array(d['projection_outer_m'])*1e6;a.axvspan(lo,hi,color=orange,alpha=.65,label='完整椭球的投影支持')
    a.set(xlabel='双指坐标和（μm）',ylabel='封存条带编号',yticks=range(8));a.legend()
    archive('F01_strip_support',f,[p],d['intervals']+[dict(support_um=[lo,hi])],'24 维椭球在双指和方向的解析支持。完整状态仅与编号 5 相交。')
    p='implicitfast_error/error_channels.csv';r=[v for v in rows(R/p) if v['metric']=='Schur_W'];f,a=canvas('同一加权范数中的原生浮点误差')
    names=['同一载荷','质量矩阵项','等式输入','有限 Newton','增量约束力','隐式分解与回代','位置及速度写回','warmstart 复制']
    a.barh(range(7),[float(v['upper']) for v in r[:7]],color=[orange if i==3 else blue for i in range(7)]);a.set_xscale('log')
    a.set(yticks=range(7),yticklabels=names[:7],xlabel='Schur W 范数误差上界（对数轴）');a.invert_yaxis()
    a.text(.98,.02,'warmstart 精确复制的附加误差为 0',transform=a.transAxes,ha='right',fontsize=8)
    archive('F02_native_error_channels',f,[p],r,'原生系数、Newton、稀疏求解及最终写回的联合有向上界。')
    p='strip5_branch_bound/full_inclusion.json';q='strip5_branch_bound/strip5_cells.csv';r=get(R/p)['radii'];c=rows(R/q);f,a=canvas('三种半径的连续覆盖与剩余预算')
    for i,v in enumerate(r):
        cr=[float(t['total_W_squared'])/float(t['budget_W_squared']) for t in c if t['radius_den']==str(v['radius_den']) and t['is_leaf']=='True']
        a.scatter(np.arange(len(cr)),cr,label='A_R/'+str(v['radius_den']),s=17,marker=('o','s','^')[i],color=(blue,orange,green)[i])
    a.axhline(1,color='k',ls='--',lw=1,label='预算上限');a.set(xlabel='该半径的叶节点（生成顺序）',ylabel='已用平方范数预算比例',ylim=(0,1.12));a.yaxis.set_major_formatter(PercentFormatter(1));a.legend(ncol=4)
    archive('F03_continuous_cover',f,[p,q],[{k:t[k] for k in ('id','parent','radius_den','total_W_squared','budget_W_squared','status_A','status_B')} for t in c],'每个半径覆盖 32 个叶，纵轴为每个叶的保守平方范数代价除以容许值。')
    p='prefix_rebinding/alternative_subcases.csv';r=rows(R/p);f,a=canvas('冻结参考后进入终端集合的时间')
    groups=[]
    for den,col in ((32,blue),(40,orange),(48,green)):
        y=sorted(float(t['first_entry_s']) for t in r if t['radius_denominator']==str(den));a.step(y,np.arange(1,len(y)+1),where='post',color=col,label='A_R/'+str(den));groups.append(dict(radius=den,sorted_first_entry_s=y))
    a.set(xlabel='从参考冻结开始计时（s）',ylabel='累计入集的在途子情况数',ylim=(0,1020));a.legend()
    archive('F04_finite_stop_cases',f,[p],groups,'相同冻结图上 986 个因果时序的入集时间。每条曲线使用相同子情况。')
    p='single_axis_preflight/static_fcl_comparison.csv';q='single_axis_preflight/receipt.json';r=sorted(rows(R/p),key=lambda t:float(t['current_m']));limit=get(R/q)['continuous_safe_domain_lower_m']*1000;f,a=canvas('单轴台架的静态碰撞净距')
    a.plot(np.arange(1,86),[1000*float(t['current_m']) for t in r],lw=2,color=blue,label='85 对，源姿态静态实查');a.axhline(limit,color=orange,ls='--',label=f'整个局部域保守下界 {limit:.3f} mm')
    a.set(xlabel='几何对按静态净距排序',ylabel='净距（mm，对数轴）',yscale='log');a.legend()
    archive('F05_static_fcl',f,[p,q],[dict(pair=[t['geometry1'],t['geometry2']],m=float(t['current_m'])) for t in r]+[dict(local_domain_lower_mm=limit)],'同一源姿态的原生 FCL 实查与封存的全局部域连续下界。')
    p='phase2_data/interface.json';d=get(R/p);f,a=canvas('历史源组可以支持哪些视觉和触觉对账')
    axvals=[d['counts']['unique_decisions'],d['counts']['unique_exposures'],d['counts']['tactile_samples'],d['supervision_by_decision']['right_only'],d['counts']['physical_groups']]
    a.barh(range(5),axvals,color=[blue,blue,green,green,gray]);a.set(yticks=range(5),yticklabels=['独立决策时刻','唯一曝光','触觉采样','右侧接触决策','物理源组'],xscale='log',xlabel='各自口径下的记录数（对数轴）');a.invert_yaxis()
    for i,v in enumerate(axvals):a.text(v*1.05,i,f'{v:,}',va='center',fontsize=9)
    a.set_xlim(1,6e5)
    archive('F06_historical_coverage',f,[p],d['counts']|d['supervision_by_decision'] if sys.version_info>=(3,9) else dict(d['counts'],**d['supervision_by_decision']),'三条已见源组的历史数据，各项分母不同。独立盲测源组为零。')
    table('figures/figure_manifest.csv',ledger)
if __name__=='__main__':make()
