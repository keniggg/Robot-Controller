"""Plot actual source geometry and full native offline query records. This script has no physics, detector or camera interface."""
import os,sys,csv,gzip
from pathlib import Path
from collections import defaultdict
from recover import D,sha,dump,csvwrite,jsonread
os.environ.setdefault('MPLCONFIGDIR',str(D/'audit/mpl_cache'))
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.ticker import PercentFormatter
F=D/'figures'
R=D/'collision_analysis/endpoint_runs'
TO=['ORIGINAL_A','STRICT_LOCAL','SMALL_CORRECTION','MAX_MARGIN']
LABELS=['Original A','Strict local','Small correction','Maximum margin']
cols=['#914149','#337a79','#315d8b','#a36c22'];red='#a74546';teal='#277a70';blue='#365c8a';grey='#4e5560'
plt.rcParams.update({'font.family':'DejaVu Sans','font.size':9,'axes.spines.top':False,'axes.spines.right':False,'axes.axisbelow':True,'axes.grid':True,'grid.alpha':.16,'axes.titlelocation':'left','pdf.fonttype':42})
def table(path):
    opener=gzip.open if path.suffix=='.gz' else open
    with opener(path,'rt',encoding='utf-8-sig',newline='') as f:return list(csv.DictReader(f))
def save(fig,tag,title,note,header,rows,inputs):
    fig.suptitle(title,x=.08,y=.976,ha='left',weight='bold',size=15)
    fig.text(.08,.903,note,size=8.4,color=grey)
    fig.text(.08,.022,'SIM-VT-ROBUST-01  |  one archived physical source  |  static geometry  |  no new motion or exposure',size=7.1,color=grey)
    fig.subplots_adjust(left=.1,right=.97,bottom=.18,top=.80,wspace=.36)
    num=F/'numerical_sources'/(tag+'.csv');csvwrite(num,header,rows)
    outputs=[F/'thesis_png'/(tag+'.png'),F/'thesis_pdf'/(tag+'.pdf')]
    for p in outputs:fig.savefig(p,dpi=170,facecolor='white')
    plt.close(fig)
    def record(p):return dict(path=str(p.relative_to(D)),sha256=sha(p))
    dump(F/'numerical_sources'/(tag+'_lineage.json'),dict(id=tag,title=title,script=record(Path(__file__).resolve()),numerical=record(num),sources=[record(p) for p in inputs],outputs=[record(p) for p in outputs]))
def fig1():
    h=D/'geometry/orig_A_projected_collision_hulls.csv';c=D/'geometry/orig_A_static_contacts.csv';rows=table(h);cc=table(c)
    fig,ax=plt.subplots(1,2,figsize=(10,5.3),sharey=True,sharex=True)
    for a,st,title in zip(ax,['nominal','with_archived_22835'],['Frozen A, nominal','Same A with error from step 22,835']):
        for geom,color,label in [(23,'#d5d8db','worktop'),(21,'#e2ac6c','carton'),(18,'#6bacad','Link7'),(20,'#5e76a1','Link8')]:
            pts=np.array([[float(r['horizontal_world_mm']),float(r['z_world_mm'])] for r in rows if r['state']==st and r['plane']=='yz' and int(r['geom_id'])==geom]);a.fill(*pts.T,color=color,alpha=.68,label=label)
        fp=[r for r in cc if r['state']==st and {int(r['geom1']),int(r['geom2'])} in ({23,20},{23,18})]
        if fp:a.scatter([float(r['world_y_m'])*1000 for r in fp],[float(r['world_z_m'])*1000 for r in fp],marker='x',color='black',zorder=5,label='finger/table contact')
        a.set(xlim=(-430,-300),ylim=(-8,70),xlabel='world y (mm)',title=title);a.axhline(0,lw=.8,color=grey);a.set_aspect('equal',adjustable='box')
        a.legend(loc='upper right',fontsize=7)
    ax[0].set_ylabel('world z (mm)')
    hdr=['record','state','geom','plane','vertex','horizontal_mm','z_mm','other_geom','static_contact_dist_mm']
    out=[['contour',r['state'],r['geom_id'],r['plane'],r['vertex'],r['horizontal_world_mm'],r['z_world_mm'],'',''] for r in rows if r['plane']=='yz']
    out += [['contact',r['state'],r['geom1'],'yz','',1000*float(r['world_y_m']),1000*float(r['world_z_m']),r['geom2'],1000*float(r['contact_dist_m'])] for r in cc]
    save(fig,'F1_fixed_A','Fixed A and the historical-error counterexample','Analytic projection of the compiled geometry in the world yz plane. Contact markers come from static 3-D constraints.',hdr,out,[h,c])
def fig3():
    src=R/'ORIGINAL_A/all_states.csv.gz'
    kinds=['historical','registered25','single','corners'];names=['All 22,835','Subset 25','Single-axis 12','Box vertices 64']
    counts=[[] for _ in kinds]
    for r in table(src):
        if r['category'] in kinds:counts[kinds.index(r['category'])].append(float(r['world'])*1000)
    fig,(a,b)=plt.subplots(1,2,figsize=(10,5.1),gridspec_kw={'width_ratios':[1.3,1]});out=[]
    for name,kind,data,col in zip(names,kinds,counts,cols):
        s=np.sort(data);vals=(np.arange(len(s))+1)/len(s)
        ix=np.unique(np.r_[np.linspace(0,len(s)-1,min(len(s),701),dtype=int),np.argmax(s>=0),np.argmax(s>=0)-1]).clip(0,len(s)-1)
        a.step(s[ix],vals[ix],where='post',lw=1.4,color=col,label=name)
        out += [[kind,len(s),'ecdf',int(k+1),float(s[k]),float(vals[k]),int(np.sum(s<0))] for k in ix]
    for i,arr in enumerate(counts):
        bad=np.sum(np.array(arr)<0);b.barh(i,bad/len(arr),color=cols[i],height=.54);b.text(min(bad/len(arr)+.02,1.02),i,f'{bad:,}/{len(arr):,}',va='center',size=8)
    b.set_yticks(np.arange(4),names);b.set_xlim(0,1.43);b.set_ylim(3.5,-.5);b.set_xticks([0,.5,1]);b.xaxis.set_major_formatter(PercentFormatter(1));b.set_xlabel('configurations with collision');b.set_title('Native contacts')
    a.set(xlabel='signed world clearance (mm)',ylabel='fraction of queried states',title='Empirical cumulative curves');a.axvline(0,color='black',ls='--',lw=.8);a.legend(fontsize=7,loc='lower right')
    save(fig,'F3_error_sets','Frozen A under four error sets','Negative values report the deepest returned FCL contact. Overlapping and correlated perturbations are not independent trials.',['set','N','statistic','sorted_rank','world_mm','cumulative_fraction','overlap_count'],out,[src])
def fig4():
    src=D/'candidate_poses/shortlist.json';osc=D/'geometry/optical_stress_summary.csv';s=jsonread(src);rr=table(osc)
    fig,(a,b)=plt.subplots(1,2,figsize=(10.4,5.2));rows=[];names=[s['original_A'],*s['candidates']]
    for i,(k,r) in enumerate(zip(TO,names)):
        look='original_A' if i==0 else k;h=next(x for x in rr if x['pose']==look and x['group']=='history')
        v=r['vs_old_A'];f=r['optics']['fov_ratio'];lo,hi=float(h['min_fov']),float(h['max_fov'])
        a.plot([lo*100,hi*100],[i,i],lw=5,solid_capstyle='round',color=cols[i],alpha=.65);a.plot(f*100,i,'D',color=cols[i],ms=6)
        b.scatter(v['target_view_deg'],r['optics']['range_m']*1000,s=55,c=cols[i])
        offset=(6,6) if i in (0,2) else (4,-12)
        b.annotate(LABELS[i],(v['target_view_deg'],r['optics']['range_m']*1000),xytext=offset,textcoords='offset points',fontsize=7)
        rows.append([k,f,lo,hi,float(h['in_nominal_task_band']),r['optics']['range_m'],v['target_view_deg'],v['camera_rotation_deg'],v['optical_center_offset_m'],v['full_area_ratio']])
    a.axvspan(20,24,color='#c5d5be',alpha=.24);a.set_ylim(3.5,-.5);a.set_yticks(np.arange(4),LABELS);a.set(xlim=(19.5,24.5),xlabel='in-frame fraction of full projection (%)',title='Nominal (diamond) and historical range')
    b.set(xlabel='change in target view direction (degrees)',ylabel='nominal working distance (mm)',title='Change relative to frozen A');b.set_xlim(-1,22);b.set_ylim(115,265)
    save(fig,'F4_optical_task','What the new poses preserve in the wrist view','Nominal geometry and projected range across the 22,835 arm-error vectors. Optical results use the fixed measured camera mount.', ['pose','nominal_fraction','history_min','history_max','history_in_band','range_m','target_view_change_deg','camera_rotation_change_deg','optical_center_change_m','full_projected_area_ratio'],rows,[src,osc])
if __name__=='__main__':
    for name in sys.argv[1:] or ['fig1','fig3','fig4']:globals()[name]()
