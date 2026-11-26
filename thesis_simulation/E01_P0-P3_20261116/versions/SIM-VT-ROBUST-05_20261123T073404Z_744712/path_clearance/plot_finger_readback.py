"""Plot exact A-to-W states and the archived-mesh cross-check, using no simulation or rendering."""
from pathlib import Path
import csv,json,os,tempfile
import numpy as np
from native_readback import D,P,sha,table,save
with tempfile.TemporaryDirectory(prefix='p3_font_cache_',dir=P) as cache:
    os.environ['MPLCONFIGDIR']=cache
    import matplotlib as mpl
    mpl.use('Agg')
    import matplotlib.pyplot as plt
    from matplotlib import font_manager
    fontpath='/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc'
    font_manager.fontManager.addfont(fontpath)
    fallback=font_manager.FontProperties(fname=fontpath).get_name()
    assert font_manager.findfont(fallback, fallback_to_default=False)
    mpl.rcParams.update({'font.family':fallback,'axes.unicode_minus':False,'pdf.fonttype':42,
      'axes.spines.top':False,'axes.spines.right':False,'font.size':10,'axes.labelsize':10})
    base='P3_AW_native_finger_diagnostic'
    f=D/'figures';paths=[P/'native_registered/actual_fcl.npz',P/'native_primary_resume01/actual_fcl.npz',P/'nominal_all_nodes.npz',P/'finger_pair_triangle_audit.csv']
    sets=[]
    for p in paths[:2]:
        a=np.load(p);sels=a['stage']=='A_to_W'
        sets.append({k:a[k][sels] for k in ('row','variant','q8','distances_m')})
    def matched(variant):
        rows=np.concatenate([s['row'][s['variant']==variant] for s in sets]);order=np.argsort(rows)
        return [np.concatenate([s[k][s['variant']==variant] for s in sets])[order] for k in ['row','q8','distances_m']]
    ix,qa,da=matched('arm_only');jx,qb,db=matched('arm_and_fingers')
    assert np.array_equal(ix,jx) and np.array_equal(ix,np.arange(31682,33765)) and np.array_equal(qa[:,:6],qb[:,:6])
    nom=np.load(paths[2])['distance_m'][ix,5]
    with paths[3].open(encoding='utf-8-sig',newline='') as fp:details={int(r['path_row']):r for r in csv.DictReader(fp) if r['segment']=='A_to_W' and r['field']=='Link8_carton'}
    delta=(db[:,5]-da[:,5])*1e6;dx=(qb[:,7]-qa[:,7])*1e6
    i0=int(np.argmax(delta))
    nums=list(dict(path_row=int(row),local_time_s=float((row-31681)*.002),nominal_fcl_mm=float(nn*1000),
       six_only_fcl_mm=float(six*1000),eight_fcl_mm=float(eight*1000),right_shift_um=float(shift),paired_fcl_delta_um=float(dd),
       triangle_audited_delta_um=details[int(row)]['triangle_pair_delta_um'] if int(row) in details else None) for row,nn,six,eight,shift,dd in zip(ix,nom,da[:,5],db[:,5],dx,delta))
    src=f/'numerical_sources'/(base+'.csv');table(src,nums)
    x=(ix-31681)*.002
    fig,ax=plt.subplots(1,2,figsize=(10.4,3.9),gridspec_kw={'width_ratios':[1.55,1]})
    a,b=ax
    a.plot(x,nom*1000,lw=1.6,color='#626d75',label='名义双指与六轴')
    a.plot(x,db[:,5]*1000,lw=2.2,color='#147774',label='借用八轴同步误差')
    a.plot(x,da[:,5]*1000,lw=1.1,color='#c77d1e',linestyle='--',label='仅借用六轴误差')
    a.set(xlabel='A→W 段内参考时间 (s)',ylabel='Link8 至 carton 的 FCL 净距 (mm)',title='固定 A→W 路径的 2,083 个配对节点')
    a.legend(frameon=False,loc='upper left',fontsize=8);a.grid(axis='y',alpha=.2)
    b.plot(x,delta,lw=.85,color='#a1adb1')
    # All plotted outliers use the same 10 nm readback diagnostic from the archived geometry.
    mark=np.abs(delta)>np.abs(dx)+.010
    b.scatter(x[mark],delta[mark],s=15,color='#bf4e45',zorder=3,label='超出指移幅度加 10 nm')
    b.fill_between(x,-abs(dx),abs(dx),color='#18675f',alpha=.16,label='右指平移幅度')
    r=details[int(ix[i0])];exact=float(r['triangle_pair_delta_um'])
    b.scatter([x[i0]],[exact],s=30,marker='D',color='#12645d',zorder=4,label='原网格独立复算')
    b.set(xlabel='A→W 段内参考时间 (s)',ylabel='相对仅六轴结果的净距变化 (μm)',title='相同六轴状态下的读数差')
    b.axhline(0,color='black',alpha=.22,lw=.6);b.grid(axis='y',alpha=.2);b.legend(frameon=False,loc='lower right',fontsize=7.5)
    fig.text(.02,.02,'历史 OBSPOSE03 误差逐步转移至冻结参考；同一 carton 场景，离线静态 FCL。曲线记录几何读数，未执行方法 B。',fontsize=8,color='#36454c')
    fig.subplots_adjust(top=.87,left=.075,right=.98,wspace=.32,bottom=.23)
    png=f/'thesis_png'/(base+'.png');pdf=f/'thesis_pdf'/(base+'.pdf')
    fig.savefig(png,dpi=210);fig.savefig(pdf,metadata={'Title':'A-to-W static FCL and mesh cross-check'});plt.close(fig)
    outputs=[src,png,pdf,Path(__file__).resolve()]
    save(P/'P3_figure_manifest.json',{'figure_id':base,'quantity':'Link8-carton separation in static native queries and isolated mesh readback','sources':{str(p.relative_to(D)):sha(p) for p in paths},
      'files':{str(p.relative_to(D)):sha(p) for p in outputs},'rows':len(ix),'source_group_count':1,'formal_motion':False})
