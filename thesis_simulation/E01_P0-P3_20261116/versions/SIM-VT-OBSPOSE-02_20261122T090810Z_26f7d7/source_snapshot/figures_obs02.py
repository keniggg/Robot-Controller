"""Draw six standalone figures from their sealed numeric JSON files."""
import argparse
import hashlib
import json
import os
from pathlib import Path
from datetime import datetime, timezone
D=Path(__file__).resolve().parents[1]
os.environ.setdefault('MPLCONFIGDIR',str(D/'audit/mpl_cache'))
os.environ['SOURCE_DATE_EPOCH']='0'
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.ticker import MaxNLocator
import numpy as np

C=['#19647E','#AA5133','#498369','#544173','#91979C']
plt.rcParams.update({'font.family':'DejaVu Sans','font.size':10,'axes.labelsize':10,'axes.titlesize':11,
                    'axes.spines.top':False,'axes.spines.right':False,'axes.axisbelow':True,
                    'pdf.fonttype':42,'figure.facecolor':'white','savefig.facecolor':'white'})

def axes(a):
    a.grid(axis='y',color='#D9DEE1',lw=.65)
def hull(a,h,**kw):
    h=np.array(h);a.fill(h[:,0],h[:,1],**kw)
def ratio_label(ax,label):
    ax.set_title(label,loc='left',fontweight='semibold',pad=10)
def chart(name,x):
    if name.startswith('F01'):
        fig,aa=plt.subplots(1,2,figsize=(9,3.8),constrained_layout=True)
        for a,k,title in zip(aa,['A','B'],['Prior pose A · bottom clipping','Prior pose B · near-full outline']):
            axes(a);ratio_label(a,title)
            a.plot(x['height_mm'],np.array(x[k])*100,c=C[0],lw=2)
            if k=='A':a.axhspan(20,24,color=C[2],alpha=.13,label='Registered A window')
            for point,mark,c,lab in [('before','o',C[3],'Before settling'),('after','s',C[1],'Settled endpoint')]:
                a.scatter(x[point]['z'],100*x[point][k],marker=mark,color=c,s=48,label=lab,zorder=4)
            a.set(xlabel='Target center height in world (mm)',ylabel='Projected area inside frame (%)')
            a.legend(frameon=False,fontsize=8,loc='best')
    elif name.startswith('F02'):
        fig,aa=plt.subplots(1,2,figsize=(10,4.2),constrained_layout=True,gridspec_kw={'width_ratios':[1.12,1]})
        a,b=aa;ratio_label(a,'Geometric envelopes for the selected A')
        a.axhspan(0,x['edge_y'],color='#ECF4F6',label='Inside image')
        hull(a,x['outer'],color=C[0],alpha=.16,label='Possible envelope')
        hull(a,x['inner'],color=C[2],alpha=.42,label='Guaranteed interior')
        pts=np.array(x['actual']+[x['actual'][0]])
        a.plot(pts[:,0],pts[:,1],color=C[3],lw=1.4,label='Reference A')
        a.axhline(x['edge_y'],c=C[1],ls='--',lw=1,label='Bottom edge')
        shell=np.array(x['outer'])
        a.set_ylim(max(shell[:,1])+16,min(shell[:,1])-16);a.set_xlabel('Image u (px)');a.set_ylabel('Image v (px)')
        a.legend(frameon=False,fontsize=7.7,loc='lower left');axes(b)
        ratio_label(b,'Strict B at the settled endpoint')
        b.barh(range(3),x['values'],color=[C[2],C[0],C[4]],height=.50)
        b.set_yticks(range(3));b.set_yticklabels(['Verified full-window\nendpoint','Best terminal-only\nendpoint','Analytic upper bound'])
        b.axvline(90,color=C[1],ls='--',lw=1.3);b.text(89,2.39,'90% goal',ha='right',color=C[1])
        for i,v in enumerate(x['values']):b.text(v+1,i,f'{v:.2f}%',va='center')
        b.set(xlim=(0,100),ylim=(-.65,2.65),xlabel='Projected area inside frame (%)')
    elif name.startswith('F03'):
        fig,aa=plt.subplots(1,2,figsize=(9.8,4.1),constrained_layout=True)
        base=np.array(x['reference_q'])
        for a,data,cols,title in [(aa[0],x['A'],(0,4),'A search · solved postures'),(aa[1],x['B'],(3,4),'B search · physical joint solutions')]:
            axes(a);ratio_label(a,title)
            for key,c,m in [('screened out',C[4],'x'),('eligible A',C[2],'o'),('strict',C[0],'o'),('operational',C[1],'^'),('supplement',C[3],'D')]:
                setq=[(np.array(v['q'])-base)*180/np.pi for v in data if v['group']==key]
                if not setq:continue
                aa0=np.asarray(setq);a.scatter(aa0[:,cols[0]],aa0[:,cols[1]],c=c,marker=m,label=key,s=31,alpha=.78)
            a.axhline(0,lw=.6,color='#AAAAAA');a.axvline(0,lw=.6,color='#AAAAAA')
            a.set(xlabel=f'Joint {cols[0]+1} offset from f1391 (deg)',ylabel=f'Joint {cols[1]+1} offset from f1391 (deg)')
            a.legend(frameon=False,fontsize=8)
    elif name.startswith('F04'):
        fig,a=plt.subplots(figsize=(10.5,2.75));a.axis('off')
        a.set_title('Three observation designs on the same carton and mount',loc='left',fontweight='semibold',pad=8)
        columns=['Design','A stable\n(%)','B stable\n(%)','Attitude / view\nchange (deg)','Scale\nB / A','Static native\nprecheck']
        tbl=a.table(cellText=x['cells'],colLabels=columns,cellLoc='center',loc='center',colWidths=[.23,.16,.17,.18,.10,.16])
        tbl.auto_set_font_size(False);tbl.set_fontsize(9.4);tbl.scale(1,2.15)
        for (i,j),cell in tbl.get_celld().items():
            cell.set_edgecolor('white');cell.set_linewidth(1);cell.set_facecolor('#285466' if i==0 else ('#EFF3F4' if i%2 else '#E1E9EB'))
            if i==0:cell.set_text_props(color='white',weight='semibold')
        fig.subplots_adjust(left=.025,right=.975,bottom=.06,top=.84)
    elif name.startswith('F05'):
        fig,aa=plt.subplots(3,1,figsize=(8,6.1),sharex=True,constrained_layout=True)
        for a,series,title,c in zip(aa,x['series'],['Near-contact A','Strict B · full-window candidate','Operational B'],[C[0],C[2],C[1]]):
            axes(a);a.axvspan(.056,.256,color=C[2],alpha=.1)
            a.plot(x['time'],np.array(series)*100,c=c,lw=2)
            a.plot([x['time'][-1]],[series[-1]*100],c=c,marker='o',ms=4)
            a.set_ylabel('In frame (%)');a.set_title(title,loc='left',fontweight='semibold',fontsize=10)
            a.yaxis.set_major_locator(MaxNLocator(4));a.ticklabel_format(useOffset=False,axis='y')
        aa[0].text(.98,.08,'Shaded: 101 stable samples',transform=aa[0].transAxes,ha='right',color='#426450',fontsize=8)
        aa[-1].set(xlabel='Time of recorded settling state (s)',xlim=(0,.256))
    else:
        fig,aa=plt.subplots(1,2,figsize=(10.5,4.3),sharey=True,constrained_layout=True)
        names=x['names'];y=np.arange(len(names))
        for a,key,title,c in zip(aa,['env_mm','self_mm'],['Robot to environment','Robot self-clearance'],[C[0],C[2]]):
            axes(a);ratio_label(a,title)
            data=x[key];a.barh(y,data,color=c,height=.55)
            for i,v in enumerate(data):a.text(v+max(data)*.018,i,f'{v:.3f}',va='center',fontsize=8)
            a.set_xlim(0,max(data)*1.23);a.set_xlabel('Certified continuous lower bound (mm)')
            a.set_yticks(y);a.set_yticklabels(names);a.invert_yaxis() if a is aa[0] else None
    return fig

def main():
    parser=argparse.ArgumentParser();parser.add_argument('--output',type=Path,default=D/'figures');args=parser.parse_args()
    for fmt in ('png','pdf'):(args.output/('thesis_'+fmt)).mkdir(parents=True,exist_ok=True)
    for source in sorted((D/'figures/numerical_sources').glob('F*.json')):
        x=json.loads(source.read_bytes()); name=source.stem;fig=chart(name,x['data'])
        for fmt in ('png','pdf'):
            target=args.output/('thesis_'+fmt)/(name+'.'+fmt)
            from io import BytesIO
            buffer=BytesIO()
            kw=dict(dpi=190) if fmt=='png' else dict(metadata={'Creator':'OBSPOSE-02 evidence plotting','CreationDate':datetime(1970,1,1,tzinfo=timezone.utc)})
            fig.savefig(buffer,format=fmt,**kw)
            payload=buffer.getvalue()
            if target.exists():
                if target.read_bytes()!=payload:raise ValueError('Existing artifact has different identity: '+str(target))
            else:
                with target.open('xb') as handle:handle.write(payload)
        plt.close(fig)
if __name__=='__main__':main()
