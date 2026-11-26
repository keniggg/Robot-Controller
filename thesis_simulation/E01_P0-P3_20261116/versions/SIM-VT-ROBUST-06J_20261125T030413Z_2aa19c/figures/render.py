"""Plot from JSON only, with no simulator, camera or controller dependencies."""
import argparse
import hashlib
import json
from pathlib import Path
import matplotlib
matplotlib.use('Agg')
from matplotlib import pyplot as plt
from matplotlib import font_manager
import numpy as np
R=Path(__file__).resolve().parent
COL=['#27666e','#716686','#9b6a32','#a53f3e']
T='#23353d'
fonts={font.name for font in font_manager.fontManager.ttflist}
cjk=next(name for name in ('Droid Sans Fallback','Microsoft YaHei','Noto Sans CJK SC','Noto Sans CJK JP') if name in fonts)
plt.rcParams.update({'font.family':['DejaVu Sans',cjk],
 'axes.unicode_minus':False,'axes.spines.top':False,'axes.spines.right':False,'pdf.fonttype':42,'axes.labelcolor':T,'text.color':T})
def draw(p,dest):
    d=json.loads(p.read_bytes());kind=d['kind']
    fig=plt.figure(figsize=(9.6,7 if kind=='cert' else 5.2))
    fig.text(.055,.925,d['title'],fontsize=18,fontweight='bold')
    if kind=='scope':
        ax=fig.add_axes([.055,.19,.90,.57]);ax.axis('off')
        tab=ax.table(cellText=d['rows'],colLabels=['证据来源','已核范围','可支持的结论'],colWidths=[.26,.31,.43],loc='center',cellLoc='left',colLoc='left',bbox=[0,0,1,1])
        tab.auto_set_font_size(False);tab.set_fontsize(11)
        for (r,c),cell in tab.get_celld().items():
            cell.set_edgecolor('white');cell.set_facecolor('#224e58' if r==0 else '#eef3f2' if r%2 else '#f6f7f7')
            if r==0:cell.get_text().set_color('white')
    if kind=='geometry':
        ax=fig.add_axes([.23,.21,.69,.53])
        ax.barh(d['names'],d['values'],color=COL,height=.58);ax.invert_yaxis();ax.set_xlim(0,max(d['values'])*1.15);ax.set_xlabel('几何对数')
        for i,v in enumerate(d['values']):ax.text(v+1,i,str(v),va='center')
        fig.text(.055,.84,f"{d['solids']} 个有效几何，{d['total']} 个无序对。")
    if kind=='reference':
        t=np.asarray(d['time_s']);q=np.asarray(d['j1_rad'])
        ax=fig.add_axes([.14,.285,.79,.48]);ax.plot(t,1000*(q-q[0]),lw=2,color=COL[0]);ax.axhline(0,color='#879295',lw=.7)
        ax.set_xlabel('参考时间 (s)');ax.set_ylabel('J1 相对首行 (mrad)');ax.grid(alpha=.18)
        fig.text(.14,.16,f"J1 首行 {q[0]:.9f} rad     双指固定参考 {1000*d['left_ref_m'][0]:.3f} / +{1000*d['right_ref_m'][0]:.3f} mm")
    if kind=='cert':
        cat=['REUSABLE','REBOUND_REQUIRED','RECOMPUTE_REQUIRED','INVALID_UNDER_NEW_IDENTITY'];labels=['复用协议','重新绑定','重新计算','旧身份失效']
        rows=d['rows']; ax=fig.add_axes([.42,.18,.53,.62]);ax.set_xlim(-.45,3.45);ax.set_ylim(len(rows)-.55,-.45)
        ax.set_yticks(range(len(rows)));ax.set_yticklabels([x['label'] for x in rows],fontsize=9);ax.set_xticks(range(4));ax.set_xticklabels(labels,fontsize=9)
        for i,r in enumerate(rows):
            k=cat.index(r['status']);ax.scatter(k,i,s=85,color=COL[k])
        ax.grid(axis='x',alpha=.22);ax.set_axisbelow(True);ax.tick_params(length=0,pad=6)
        fig.text(.055,.855,'14 项逐项审查，结论仅适用于表中指定的对象和证据。',fontsize=10)
    fig.text(.055,.045,d['note'],fontsize=9)
    for ext in ('png','pdf'):
        folder=dest/('thesis_'+ext);folder.mkdir(exist_ok=True,parents=True)
        opts={'dpi':165} if ext=='png' else {'metadata':{'CreationDate':None,'ModDate':None}}
        fig.savefig(folder/(p.stem+'.'+ext),**opts)
    plt.close(fig)
def main():
    pa=argparse.ArgumentParser();pa.add_argument('--out',type=Path,default=R);dest=pa.parse_args().out
    entries=[]
    for p in sorted((R/'numerical_sources').glob('*.json')):
        draw(p,dest)
        paths=[p,R/'render.py',R/'prepare.py',dest/'thesis_png'/(p.stem+'.png'),dest/'thesis_pdf'/(p.stem+'.pdf')]
        entries.append(dict(id=p.stem,files={str(x.relative_to(dest) if dest in x.parents else x.relative_to(R)):hashlib.sha256(x.read_bytes()).hexdigest() for x in paths}))
    (dest/'manifest.json').write_text(json.dumps(entries,ensure_ascii=False,indent=2)+'\n',encoding='utf-8')
if __name__=='__main__':main()
